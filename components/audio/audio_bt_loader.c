/*
 * audio_bt_loader.c: Redirects CoreAudio's HAL plug-in directory lookup so BTAudioHALPlugin.driver
 * loads from /hakios/lib/HAL/BTAudioHALPlugin.driver/BTAudioHALPlugin when not present in /System.
 *
 * Adapted from hxfuxyy/iPadOS-nabu (components/audio/audio_bt_loader.c).
 */
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <mach/mach.h>
#include <mach/vm_map.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static const char apple_hal_dir[] = "/Library/Apple/Audio/Plug-Ins/HAL";
static const char hakios_hal_dir[] = "/hakios/lib/HAL";
static const char system_bt_plugin[] = "/System/Library/Audio/Plug-Ins/HAL/BTAudioHALPlugin.driver/BTAudioHALPlugin";
static const char hakios_bt_plugin[] = "/hakios/lib/HAL/BTAudioHALPlugin.driver/BTAudioHALPlugin";

static bool
should_redirect_bt_hal(void)
{
	return access(system_bt_plugin, F_OK) != 0 && access(hakios_bt_plugin, F_OK) == 0;
}

static bool
is_coreaudio_image(const struct mach_header *mh)
{
	uint32_t count = _dyld_image_count();

	for (uint32_t i = 0; i < count; i++) {
		if (_dyld_get_image_header(i) == mh) {
			const char *name = _dyld_get_image_name(i);

			return name != NULL && strstr(name, "/CoreAudio.framework/CoreAudio") != NULL;
		}
	}
	return false;
}

static const void *
find_cstring_in_text(const struct mach_header_64 *mh, intptr_t slide, const char *needle, size_t needle_len)
{
	const uint8_t *cmd = (const uint8_t *)(mh + 1);

	for (uint32_t i = 0; i < mh->ncmds; i++) {
		const struct load_command *lc = (const struct load_command *)cmd;

		if (lc->cmd == LC_SEGMENT_64) {
			const struct segment_command_64 *seg = (const struct segment_command_64 *)lc;

			if (strcmp(seg->segname, "__TEXT") == 0 && seg->vmsize >= needle_len) {
				const uint8_t *base = (const uint8_t *)(seg->vmaddr + (uintptr_t)slide);
				const uint8_t *p = base;
				const uint8_t *end = base + seg->vmsize;

				while (p + needle_len <= end) {
					const uint8_t *hit = memchr(p, needle[0], (size_t)(end - p));

					if (hit == NULL || hit + needle_len > end) {
						break;
					}
					if ((hit == base || hit[-1] == '\0') && memcmp(hit, needle, needle_len) == 0) {
						return hit;
					}
					p = hit + 1;
				}
			}
		}
		cmd += lc->cmdsize;
	}
	return NULL;
}

static unsigned
patch_segment_pointers(const struct segment_command_64 *seg, intptr_t slide, uintptr_t target, uintptr_t replacement)
{
	uintptr_t start = ((seg->vmaddr + (uintptr_t)slide) + sizeof(uintptr_t) - 1) & ~(sizeof(uintptr_t) - 1);
	uintptr_t end = (seg->vmaddr + (uintptr_t)slide + seg->vmsize) & ~(sizeof(uintptr_t) - 1);
	bool restore_ro = (seg->initprot & VM_PROT_WRITE) == 0 || strcmp(seg->segname, "__DATA_CONST") == 0;
	unsigned patched = 0;

	for (uintptr_t addr = start; addr + sizeof(uintptr_t) <= end; addr += sizeof(uintptr_t)) {
		uintptr_t *slot = (uintptr_t *)addr;

		if (*slot != target) {
			continue;
		}
		vm_address_t page = (vm_address_t)addr & ~(vm_address_t)(vm_page_size - 1);

		if (vm_protect(mach_task_self(), page, vm_page_size, FALSE,
		        VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY) != KERN_SUCCESS) {
			continue;
		}
		*slot = replacement;
		if (restore_ro) {
			vm_protect(mach_task_self(), page, vm_page_size, FALSE, VM_PROT_READ);
		}
		patched++;
	}
	return patched;
}

static void
on_image_added(const struct mach_header *mh, intptr_t slide)
{
	static bool redirected;
	const struct mach_header_64 *mh64;
	const void *target_str;
	const uint8_t *cmd;
	unsigned patched = 0;

	if (__atomic_load_n(&redirected, __ATOMIC_RELAXED)) {
		return;
	}
	if (mh == NULL || mh->magic != MH_MAGIC_64 || !should_redirect_bt_hal() || !is_coreaudio_image(mh)) {
		return;
	}
	mh64 = (const struct mach_header_64 *)mh;
	target_str = find_cstring_in_text(mh64, slide, apple_hal_dir, sizeof(apple_hal_dir));
	if (target_str == NULL) {
		return;
	}

	cmd = (const uint8_t *)(mh64 + 1);
	for (uint32_t i = 0; i < mh64->ncmds; i++) {
		const struct load_command *lc = (const struct load_command *)cmd;

		if (lc->cmd == LC_SEGMENT_64) {
			const struct segment_command_64 *seg = (const struct segment_command_64 *)lc;

			if (strcmp(seg->segname, "__DATA_CONST") == 0 || strcmp(seg->segname, "__DATA") == 0) {
				patched += patch_segment_pointers(seg, slide, (uintptr_t)target_str,
				    (uintptr_t)hakios_hal_dir);
			}
		}
		cmd += lc->cmdsize;
	}

	if (patched > 0 && !__atomic_exchange_n(&redirected, true, __ATOMIC_RELAXED)) {
		fprintf(stderr, "hakios: audio: redirected %s -> %s in CoreAudio (%u slot%s)\n",
		    apple_hal_dir, hakios_hal_dir, patched, patched == 1 ? "" : "s");
	}
}

__attribute__((constructor))
static void
audio_bt_loader_init(void)
{
	if (!should_redirect_bt_hal()) {
		return;
	}
	_dyld_register_func_for_add_image(on_image_added);
}
