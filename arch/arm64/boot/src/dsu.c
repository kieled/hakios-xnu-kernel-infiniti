/* Part of the loader (included by loader.c, not compiled alone): the Darwin system image as an Android DSU image ("oem dsu"). */
/* ------------------------------------------------------------------------ */
/* The Darwin system image as an Android DSU image ("oem dsu")                  */

/*
 * Android's Dynamic System Updates keep an installed image in userdata as a pinned file, written
 * beneath the metadata encryption (libfiemap maps it with dm-linear onto the raw partition and
 * writes it through that), so on the storage it is plaintext. Where it is, libfiemap writes down
 * in /metadata/gsi/dsu/<slot>/lp_metadata: a liblp geometry block (4 KB) followed by a metadata
 * header and tables whose one partition, "system_gsi", lists the extents in 512-byte sectors of
 * userdata. /metadata is not encrypted; this loader has no ext4 reader and does not need one: the
 * file is small, and its blocks are found by their magic in the raw partition.
 *
 * "oem dsu"            say what was found (read only)
 * "oem dsu load N"     read the first N bytes (hex) of system_gsi into the resident area: the image
 *                      the kernel mounts as /dev/md0, as "oem ramdisk" would have had it over USB
 * "oem dsu patch OFF"  the next download is written into system_gsi at byte OFF (hex), through its
 *                      extents and read back (dsu_write.c): the one thing here that writes to the
 *                      storage, and it writes inside the image only
 */

static efi_block_io *dsu_patch_data;     /* "oem dsu patch": the next download goes into the image */
static uint64_t dsu_patch_offset;

static void
dsu_command(char *cmd)
{
	efi_block_io *data;
	struct payload_info pi;
	uint64_t want, got = 0, t0;
	uint8_t *dest;

	log_len = 0;
	/*
	 * (the storage only through UEFI's own transfer list, as the block service and the log's writer use it: a read
	 * rings the controller's doorbell too, and after a run whose list could not be put back that slot is the kernel's)
	 */
	if (!hc_list_is_uefis()) {
		hc_print_state("DSU not looked for");
		dsu_patch_data = NULL;
		fb_reply("FAIL", "the storage is not UEFI's now (see oem log)");
		return;
	}
	if (!dsu_find(&data)) {
		dsu_patch_data = NULL;  /* (a patch armed before is not written by a table this look refused) */
		fb_reply("FAIL", "no DSU image (see oem log)");
		return;
	}
	if (starts_with(cmd, "oem dsu patch ")) {
		/*
		 * "oem dsu patch OFFSET" (hex): the next download (whole blocks, at most the download buffer)
		 * replaces those bytes of the image on the storage -- and in the resident area, if the image
		 * is loaded there.
		 */
		const char *c = cmd + 14;

		if (!number_given(&c, 16, &dsu_patch_offset) || *c != 0 || dsu_patch_offset >= dsu_bytes ||
		    dsu_patch_offset % data->media->block_size) {
			fb_reply("FAIL", "bad offset");
			return;
		}
		dsu_patch_data = data;
		fb_reply("OKAY", "");
		return;
	}
	if (!starts_with(cmd, "oem dsu load ")) {
		fb_reply("OKAY", "");
		return;
	}
	{
		const char *c = cmd + 13;

		if (!number_given(&c, 16, &want) || *c != 0) {
			want = 0;
		}
	}
	parse_payload(&pi, 0);
	if (want == 0 || want > dsu_bytes || !choose_window(&pi) || win_size <= RESIDENT_RD_OFFSET + RESIDENT_RD_RESERVE ||
	    want > win_size - RESIDENT_RD_OFFSET - RESIDENT_RD_RESERVE) {
		fb_reply("FAIL", "bad size or no memory window");
		return;
	}
	log_len = 0;
	dest = (uint8_t *)(win_base + RESIDENT_RD_OFFSET);
	t0 = READ_SYSREG(CNTVCT_EL0);
	for (unsigned x = 0; x < dsu_extents && got < want; x++) {
		uint64_t bs = data->media->block_size;

		if (bs == 0 || dsu_extent[x].sector > ~0ULL / 512ULL || dsu_extent[x].count > ~0ULL / 512ULL) {
			resident_rd_size = 0;
			fb_reply("FAIL", "extent overflow");
			return;
		}
		uint64_t start = dsu_extent[x].sector * 512ULL, left = dsu_extent[x].count * 512ULL;

		if (start % bs || left > ~0ULL - start) {
			resident_rd_size = 0;
			fb_reply("FAIL", "extent not block aligned");
			return;
		}
		while (left > 0 && got < want) {
			uint64_t n = left < (8u << 20) ? left : (8u << 20);

			if (want - got < n) {
				n = (want - got + bs - 1) / bs * bs;
			}
			if (EFI_ERROR(data->read_blocks(data, data->media->media_id, start / bs, n, dest + got))) {
				print("dsu: read failed at sector %x\n", start / 512);
				resident_rd_size = 0;
				fb_reply("FAIL", "read failed");
				return;
			}
			if (wdt_armed) {
				wdt_pet();
			}
			start += n;
			left -= n;
			got += n;
		}
	}
	resident_rd_size = want;
	print("dsu: %d bytes read into the resident area in %d ms\n", want,
	    (READ_SYSREG(CNTVCT_EL0) - t0) / (READ_SYSREG(CNTFRQ_EL0) / 1000));
	fb_reply("OKAY", "");
}

/*
 * Untethered DSU boot: load verified DBT1 + XNUP payload from DSU_UNTETHER_OFFSET in system_gsi into
 * PAYLOAD_BASE and stream the APFS root image at offset 0 into the resident area (win_base + RESIDENT_RD_OFFSET).
 */
static int
dsu_untethered_load(void)
{
	static struct dsu_untether_hdr hdr;
	efi_block_io *data = NULL;
	struct payload_info pi;
	uint64_t bs, apfs_size = 0, aligned_pay, off, got = 0, t0;
	uint32_t head_crc, pay_crc;
	uint8_t *dest;

	_Static_assert(sizeof(ufs_buffer) == (1024u * 1024u), "ufs_buffer must be 1 MiB");

	memset((void *)(uintptr_t)PAYLOAD_BASE, 0, 64);
	flush_dcache(PAYLOAD_BASE, PAYLOAD_BASE + 64);

	if (!hc_list_is_uefis()) {
		hc_print_state("DSU untethered not looked for");
		return 0;
	}
	if (!dsu_find(&data)) {
		return 0;
	}
	bs = data->media->block_size;
	if (bs != 4096 || dsu_bytes < DSU_UNTETHER_OFFSET + 8192ULL) {
		print("dsu: untethered bad geometry (bs=%d dsu_bytes=%d)\n", bs, dsu_bytes);
		return 0;
	}
	if (EFI_ERROR(dsu_read(data, 0, sizeof(ufs_buffer), ufs_buffer))) {
		print("dsu: untethered APFS head read failed\n");
		return 0;
	}
	if (!dsu_apfs_nxsb_size(ufs_buffer, &apfs_size)) {
		print("dsu: untethered invalid APFS NXSB superblock\n");
		return 0;
	}
	head_crc = dsu_crc32(ufs_buffer, sizeof(ufs_buffer));

	if (EFI_ERROR(dsu_read(data, DSU_UNTETHER_OFFSET, 4096, ufs_buffer))) {
		print("dsu: untethered DBT1 header read failed\n");
		return 0;
	}
	if (!dsu_untether_hdr_valid(ufs_buffer, dsu_bytes, PAYLOAD_MAX_SIZE - 0x100000ULL, &hdr)) {
		print("dsu: untethered invalid DBT1 header\n");
		return 0;
	}
	if (hdr.apfs_size != apfs_size || hdr.apfs_head_crc32 != head_crc) {
		print("dsu: untethered APFS mismatch (hdr_sz=%d got_sz=%d hdr_crc=%x got_crc=%x)\n",
		    hdr.apfs_size, apfs_size, (uint64_t)hdr.apfs_head_crc32, (uint64_t)head_crc);
		return 0;
	}

	aligned_pay = (hdr.payload_size + bs - 1) / bs * bs;
	/* Clean & invalidate destination buffer before DMA-backed block reads (defense-in-depth). */
	flush_dcache(PAYLOAD_BASE, PAYLOAD_BASE + aligned_pay);
	off = 0;
	while (off < aligned_pay) {
		uint64_t chunk = aligned_pay - off;
		if (chunk > (4ULL << 20)) {
			chunk = 4ULL << 20;
		}
		if (EFI_ERROR(dsu_read(data, DSU_UNTETHER_OFFSET + 4096ULL + off, chunk,
		    (uint8_t *)(uintptr_t)PAYLOAD_BASE + off))) {
			print("dsu: untethered payload read failed at %x\n", off);
			goto fail;
		}
		if (wdt_armed) {
			wdt_pet();
		}
		off += chunk;
	}

	pay_crc = dsu_crc32((const uint8_t *)(uintptr_t)PAYLOAD_BASE, hdr.payload_size);
	if (pay_crc != hdr.payload_crc32) {
		print("dsu: untethered payload CRC mismatch (want=%x got=%x)\n",
		    (uint64_t)hdr.payload_crc32, (uint64_t)pay_crc);
		goto fail;
	}
	flush_dcache(PAYLOAD_BASE, PAYLOAD_BASE + aligned_pay);

	if (!parse_payload(&pi, 1) || pi.kernel == NULL || pi.usb_mode) {
		print("dsu: untethered payload invalid or usb_mode set\n");
		goto fail;
	}
	if (!choose_window(&pi) || win_size <= RESIDENT_RD_OFFSET + RESIDENT_RD_RESERVE ||
	    apfs_size > win_size - RESIDENT_RD_OFFSET - RESIDENT_RD_RESERVE) {
		print("dsu: untethered no memory window for %d bytes\n", apfs_size);
		goto fail;
	}

	dest = (uint8_t *)(uintptr_t)(win_base + RESIDENT_RD_OFFSET);
	t0 = READ_SYSREG(CNTVCT_EL0);
	for (unsigned x = 0; x < dsu_extents && got < apfs_size; x++) {
		if (dsu_extent[x].sector > ~0ULL / 512ULL || dsu_extent[x].count > ~0ULL / 512ULL) {
			print("dsu: untethered extent %u overflow\n", x);
			goto fail;
		}
		uint64_t start = dsu_extent[x].sector * 512ULL;
		uint64_t left = dsu_extent[x].count * 512ULL;

		if (start % bs != 0 || left % bs != 0 || left > ~0ULL - start) {
			print("dsu: untethered extent %u not block aligned\n", x);
			goto fail;
		}
		while (left > 0 && got < apfs_size) {
			uint64_t n = left < (8u << 20) ? left : (8u << 20);

			if (apfs_size - got < n) {
				n = (apfs_size - got + bs - 1) / bs * bs;
			}
			if (EFI_ERROR(data->read_blocks(data, data->media->media_id, start / bs, n, dest + got))) {
				print("dsu: untethered APFS read failed at sector %x\n", start / 512ULL);
				goto fail;
			}
			if (wdt_armed) {
				wdt_pet();
			}
			start += n;
			left -= n;
			got += n;
		}
	}
	if (got < apfs_size) {
		print("dsu: untethered short APFS read (%d < %d)\n", got, apfs_size);
		goto fail;
	}

	resident_rd_size = apfs_size;
	print("dsu: untethered loaded %d bytes from system_gsi in %d ms\n", apfs_size,
	    (READ_SYSREG(CNTVCT_EL0) - t0) / (READ_SYSREG(CNTFRQ_EL0) / 1000));
	return 1;

fail:
	resident_rd_size = 0;
	memset((void *)(uintptr_t)PAYLOAD_BASE, 0, 64);
	flush_dcache(PAYLOAD_BASE, PAYLOAD_BASE + 64);
	return 0;
}
