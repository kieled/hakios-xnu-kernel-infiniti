/* Part of the loader (included by loader.c, not compiled alone): the battery, read through the firmware's charger protocols. */
static void print(const char *fmt, ...);
static void flush_log(void);
static void put_char(char c);

/* A voltage-only fallback is deliberately conservative; the real QG SOC wins whenever available. */
static int
soc_from_voltage(uint32_t mv)
{
	/* Dual-cell 2S packs (e.g. OnePlus 15 ~6.6-8.9 V) normalize to per-cell mV. */
	if (mv > 5500) mv /= 2;
	if (mv <= 3300) return 0;
	if (mv < 3700) return (int)((mv - 3300) * 10 / 400);
	if (mv < 3900) return 10 + (int)((mv - 3700) * 40 / 200);
	if (mv < 4200) return 50 + (int)((mv - 3900) * 40 / 300);
	if (mv < 4400) return 90 + (int)((mv - 4200) * 10 / 200);
	return 100;
}

/* Read-only status query.  No TakeAction call and no charger-limit writes are made here. */
static void
charger_poll(void)
{
	struct qcom_battery_status status;
	uint32_t action = 0xffffffffu, flags = 0, voltage = 0;
	uint8_t present = 0, plugged = 0;
	efi_status s;
	efi_status presence_status = (efi_status)-1, charger_status = (efi_status)-1;
	efi_status voltage_status = (efi_status)-1, gauge_status = (efi_status)-1;
	int have_soc = 0, have_voltage = 0;

	if (!charger_enabled) {
		return;
	}
	memset(&status, 0, sizeof(status));

	int noself = str_eq(PLAT->name, "infiniti");

	charger_shared.sequence++;
	__asm__ volatile ("dmb ish" ::: "memory");
	if (CHARGER_EX != NULL) {
		if (noself) {
			efi_charger_ex_noself *ex = (efi_charger_ex_noself *)CHARGER_EX;
			presence_status = ex->get_battery_presence(&present);
			s = presence_status;
			if (!EFI_ERROR(s) && present) flags |= LOADER_BATTERY_PRESENT;
			charger_status = ex->get_charger_presence(&plugged);
			s = charger_status;
			if (!EFI_ERROR(s) && plugged) flags |= LOADER_BATTERY_CHARGER_PRESENT;
			voltage_status = ex->get_battery_voltage(&voltage);
		} else {
			presence_status = CHARGER_EX->get_battery_presence(CHARGER_EX, &present);
			s = presence_status;
			if (!EFI_ERROR(s) && present) flags |= LOADER_BATTERY_PRESENT;
			charger_status = CHARGER_EX->get_charger_presence(CHARGER_EX, &plugged);
			s = charger_status;
			if (!EFI_ERROR(s) && plugged) flags |= LOADER_BATTERY_CHARGER_PRESENT;
			voltage_status = CHARGER_EX->get_battery_voltage(CHARGER_EX, &voltage);
		}
		s = voltage_status;
		if (!EFI_ERROR(s) && voltage >= 2500 && voltage <= 10000) {
			have_voltage = 1;
			flags |= LOADER_BATTERY_VOLTAGE_VALID;
			charger_shared.voltage_mv = (int32_t)voltage;
		}
	}
	if (QCOM_CHARGER != NULL) {
		if (noself) {
			efi_qcom_charger_noself *qc = (efi_qcom_charger_noself *)QCOM_CHARGER;
			gauge_status = qc->get_charging_action(&action, &status, 0);
		} else {
			gauge_status = QCOM_CHARGER->get_charging_action(QCOM_CHARGER, &action, &status, 0);
		}
		s = gauge_status;
		if (!EFI_ERROR(s)) {
			charger_shared.charger_action = action;
			if (status.battery_voltage_mv >= 2500 && status.battery_voltage_mv <= 10000) {
				charger_shared.voltage_mv = status.battery_voltage_mv;
				have_voltage = 1;
				flags |= LOADER_BATTERY_VOLTAGE_VALID;
			}
			/*
			 * GetChargingAction returns the firmware's state of charge in word [2] of its
			 * output (confirmed by dumping the raw buffer on this device). We use it as-is
			 * EXCEPT when the fuel gauge is clearly not ready yet: right after initialize()
			 * it can report a near-empty SOC while the cell voltage says otherwise, which is
			 * where the old "shows 1% on a half-full battery" came from. A Li-ion cell above
			 * ~3.6 V is never under 5%, so in that case we distrust the gauge and fall back to
			 * the voltage estimate below until it settles.
			 */
			if (status.state_of_charge >= 0 && status.state_of_charge <= 100) {
				int vmv = have_voltage ? charger_shared.voltage_mv : 0;
				int cell_mv = vmv > 5500 ? vmv / 2 : vmv;
				if (status.state_of_charge < 5 && cell_mv > 3600) {
					/* fuel gauge not settled; leave it to the voltage fallback */
				} else {
					charger_shared.soc_percent = status.state_of_charge;
					have_soc = 1;
					flags |= LOADER_BATTERY_VALID;
				}
			}
			charger_shared.current_ma = status.charge_current_ma;
			charger_shared.temperature_c = status.battery_temperature_c;
		}
	}
	if (!have_soc && have_voltage) {
		charger_shared.soc_percent = soc_from_voltage((uint32_t)charger_shared.voltage_mv);
		flags |= LOADER_BATTERY_VALID | LOADER_BATTERY_SOC_ESTIMATED;
	}
	if (plugged && charger_shared.soc_percent < 100) {
		flags |= LOADER_BATTERY_CHARGING;
	}
	charger_shared.flags = flags;
	charger_shared.polls++;
	if (!(flags & LOADER_BATTERY_VALID)) charger_shared.failures++;
	if (charger_shared.polls == 1 || !(flags & LOADER_BATTERY_VALID)) {
		print("battery: query status presence=%x charger=%x voltage=%x gauge=%x; present=%d plugged=%d raw_v=%d action=%x\n",
		    (uint64_t)presence_status, (uint64_t)charger_status, (uint64_t)voltage_status,
		    (uint64_t)gauge_status, (uint64_t)present, (uint64_t)plugged, (uint64_t)voltage, (uint64_t)action);
	}
	__asm__ volatile ("dmb ish" ::: "memory");
	charger_shared.sequence++;
	clean_dcache((uint64_t)(uintptr_t)&charger_shared,
	    (uint64_t)(uintptr_t)&charger_shared + sizeof(charger_shared));
}
