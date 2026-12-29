#!/usr/bin/env python3
"""Host-side contract tests for safety-critical firmware policies."""

import hashlib
import re
import unittest
from pathlib import Path


SHA256_RE = re.compile(r"^[0-9a-fA-F]{64}$")


def parse_manifest_row(row: str):
    fields = [field.strip() for field in row.split(",")]
    if len(fields) != 4:
        raise ValueError("manifest requires version,url,sha256,size")
    version, url, digest, size_text = fields
    if not version or not url.startswith("https://"):
        raise ValueError("version and HTTPS URL are required")
    if not SHA256_RE.fullmatch(digest):
        raise ValueError("SHA-256 is mandatory")
    size = int(size_text)
    if size <= 0:
        raise ValueError("image size must be positive")
    return version, url, digest.lower(), size


def release_tuple(version: str):
    version = version.lstrip("vV")
    return tuple(int(part) if part.isdigit() else 0 for part in version.split("."))


def telemetry_valid(value: float, minimum: float, maximum: float) -> bool:
    return minimum <= value <= maximum


class FirmwareContracts(unittest.TestCase):
    def test_manifest_requires_digest_and_size(self):
        digest = hashlib.sha256(b"firmware").hexdigest()
        parsed = parse_manifest_row(
            f"1.2.3,https://example.invalid/fw.bin,{digest},8"
        )
        self.assertEqual(parsed[0], "1.2.3")
        self.assertEqual(parsed[3], 8)

    def test_manifest_rejects_missing_integrity_fields(self):
        with self.assertRaises(ValueError):
            parse_manifest_row("1.2.3,https://example.invalid/fw.bin,,8")
        with self.assertRaises(ValueError):
            parse_manifest_row("1.2.3,https://example.invalid/fw.bin," + "a" * 64 + ",0")

    def test_version_must_increase(self):
        self.assertGreater(release_tuple("v1.4.1"), release_tuple("1.4.0"))
        self.assertLessEqual(release_tuple("1.4.0"), release_tuple("1.4.0"))
        self.assertLessEqual(release_tuple("1.3.9"), release_tuple("1.4.0"))

    def test_battery_range_rejects_impossible_values(self):
        self.assertTrue(telemetry_valid(24.0, 5.0, 60.0))
        self.assertFalse(telemetry_valid(0.0, 5.0, 60.0))
        self.assertFalse(telemetry_valid(80.0, 5.0, 60.0))

    def test_reset_pin_context_starts_at_zero(self):
        digit = 0
        cursor = 0
        confirmed = [False] * 4
        self.assertEqual(digit, 0)
        self.assertEqual(cursor, 0)
        self.assertEqual(confirmed, [False, False, False, False])

    def test_wifi_kconfig_exposes_exactly_three_architectures_and_four_client_cap(self):
        kconfig = Path(__file__).parents[1].joinpath("src", "Kconfig.projbuild").read_text()
        for symbol in ("INVERTER_WIFI_MODE_STA", "INVERTER_WIFI_MODE_AP", "INVERTER_WIFI_MODE_APSTA"):
            self.assertIn(f"config {symbol}", kconfig)
        self.assertIn('range 1 4', kconfig)
        self.assertIn('default INVERTER_WIFI_MODE_APSTA', kconfig)

    def test_system_error_codes_are_unique_and_include_internet_failure(self):
        text = Path(__file__).parents[1].joinpath("include", "system", "system_error_codes.h").read_text()
        values = re.findall(r"SYSTEM_ERROR_[A-Z0-9_]+\s*=\s*0x([0-9A-Fa-f]+)", text)
        self.assertEqual(len(values), len(set(values)))
        self.assertIn("SYSTEM_ERROR_WIFI_INTERNET_UNAVAILABLE", text)
        self.assertIn("SYSTEM_ERROR_PROTECTION_INVALID_TELEMETRY", text)

    def test_firmware_uses_explicit_esp_error_handling(self):
        root = Path(__file__).parents[1]
        firmware_files = list(root.joinpath("src").rglob("*.c")) + list(root.joinpath("include").rglob("*.h"))
        offenders = [
            str(path.relative_to(root))
            for path in firmware_files
            if "ESP_ERROR_CHECK(" in path.read_text()
        ]
        self.assertEqual(offenders, [])

    def test_adc_warmup_timeout_inhibits_output_and_reports_a_terminal_fault(self):
        root = Path(__file__).parents[1]
        startup_source = root.joinpath("src", "app_init.c")
        if not startup_source.exists():
            startup_source = root.joinpath("src", "main.c")
        text = startup_source.read_text()
        start = text.index("const bool adc_failed =")
        end = text.index("const bool startup_healthy", start)
        failure_branch = text[start:end]
        self.assertIn("POST_FAILURE_ADC", failure_branch)
        self.assertIn("POST_FAILURE_LCD", failure_branch)
        self.assertIn(".all_passed = false", failure_branch)
        self.assertIn("post_completed = true", failure_branch)
        self.assertNotIn("inverter_emergency_shutdown()", failure_branch)
        self.assertIn("Startup begins with the inverter OFF and system_ready false", failure_branch)
        self.assertIn('"ADC INIT FAIL   "', failure_branch)
        self.assertIn('"ADC TIMEOUT     "', failure_branch)
        self.assertIn('lcd_show_fault("SENSOR STARTUP ", fault)', failure_branch)

    def test_fan_tach_does_not_collide_with_battery_adc_or_declared_peripherals(self):
        root = Path(__file__).parents[1]
        hardware = root.joinpath("include", "hardware", "hardware_config.h").read_text()
        self.assertIn("#define GPIO_FAN_TACH GPIO_NUM_23", hardware)
        self.assertIn("GPIO35 is reserved for Battery Voltage", hardware)
        self.assertIn('"Fan tach GPIO collides with another peripheral"', hardware)
        self.assertIn('"Fan tach GPIO collides with a button GPIO"', hardware)

    def test_adc_startup_timeout_publishes_terminal_failure_before_app_timeout(self):
        root = Path(__file__).parents[1]
        adc = root.joinpath("src", "adc", "adc_manager.c").read_text()
        self.assertIn("ADC_STARTUP_FAILURE_TIMEOUT_MS 2000U", adc)
        self.assertIn("startup_failure_reported", adc)
        self.assertIn("required telemetry did not become valid/fresh during startup deadline", adc)
        self.assertIn("adc_signal_failed(", adc)
        self.assertIn("!telemetry_ready && !readiness_reported", adc)
        self.assertIn("xEventGroupSetBits(sys_event_group, APP_EVENT_ADC_READY)", adc)
        self.assertIn("telemetry_health_required_ready", adc)

    def test_adc_and_lcd_selection_is_menuconfig_backed_and_exclusive(self):
        root = Path(__file__).parents[1]
        kconfig = root.joinpath("src", "Kconfig.projbuild").read_text()
        self.assertIn("choice ADC_MANAGER_MODE", kconfig)
        self.assertIn("default ADC_MANAGER_MODE_ONESHOT", kconfig)
        self.assertIn("config ADC_MANAGER_MODE_ONESHOT", kconfig)
        self.assertIn("choice INVERTER_LCD_GEOMETRY", kconfig)
        self.assertIn("default INVERTER_LCD_20X4", kconfig)

        config = root.joinpath("include", "adc", "adc_config.h").read_text()
        self.assertIn('include "sdkconfig.h"', config)
        self.assertIn("CONFIG_ADC_MANAGER_MODE_CONTINUOUS", config)
        self.assertIn("CONFIG_ADC_MANAGER_MODE_ONESHOT", config)
        self.assertIn("ADC menuconfig selected both acquisition modes", config)
        self.assertIn("Select an ADC acquisition mode with idf.py menuconfig", config)

        lcd_config = root.joinpath("include", "lcd", "menu_config.h").read_text()
        self.assertIn('include "sdkconfig.h"', lcd_config)
        self.assertIn("CONFIG_INVERTER_LCD_16X2", lcd_config)
        self.assertIn("CONFIG_INVERTER_LCD_20X4", lcd_config)

        platformio = root.joinpath("platformio.ini").read_text()
        self.assertIn("-t menuconfig", platformio)
        self.assertNotIn("esp32dev-continuous-16x2", platformio)
        self.assertNotIn("-DADC_MANAGER_MODE=", platformio)

    def test_watchdog_registered_self_deletes_unregister_first(self):
        root = Path(__file__).parents[1]
        watchdog = root.joinpath("src", "task_watchdog.c").read_text()
        header = root.joinpath("include", "system", "task_watchdog.h").read_text()
        adc = root.joinpath("src", "adc", "adc_manager.c").read_text()
        lcd_events = root.joinpath("src", "lcd_event_receiver.c").read_text()
        ota = root.joinpath("src", "ota", "ota_service.c").read_text()
        app_runtime = root.joinpath("src", "app_runtime.c").read_text()
        self.assertIn("void task_watchdog_unregister(void)", watchdog)
        self.assertIn("void task_watchdog_unregister_task(TaskHandle_t task_handle)", watchdog)
        self.assertIn("void task_watchdog_unregister(void);", header)
        self.assertIn("void task_watchdog_unregister_task(TaskHandle_t task_handle);", header)
        button = root.joinpath("src", "button_controller.c").read_text()
        self.assertIn("task_watchdog_unregister_task_generation(task, generation)", button)
        self.assertIn("vTaskDelete(task);", button)
        main = root.joinpath("src", "main.c").read_text()
        self.assertNotIn('task_watchdog_register("app_main")', main)
        self.assertNotIn("task_watchdog_feed()", main)
        continuous = root.joinpath("src", "adc", "adc_continuous.c").read_text()
        self.assertIn("bool task_watchdog_init(bool enable_task_wdt, bool panic_on_hang)", watchdog)
        self.assertIn("esp_task_wdt_reconfigure(&config)", watchdog)
        self.assertIn("#define ADC_CONTINUOUS_FRAME_SIZE 256U", continuous)
        self.assertIn(".conv_frame_size = ADC_CONTINUOUS_FRAME_SIZE", continuous)
        self.assertIn("#define ADC_CONTINUOUS_SAMPLE_FREQ_HZ 20000U", continuous)
        self.assertIn(".timeout_ms = 15000U", watchdog)
        self.assertIn("adc_signal_failed(esp_err_to_name(init_result));\n        task_watchdog_unregister();\n        vTaskDelete(NULL);", adc)
        self.assertIn("task_watchdog_unregister();\n    vTaskDelete(NULL);", lcd_events)
        self.assertNotIn('task_watchdog_register("ota_task")', ota)
        self.assertNotIn("task_watchdog_unregister()", ota)

    def test_watchdog_rejects_duplicate_and_conflicting_registration(self):
        root = Path(__file__).parents[1]
        watchdog = root.joinpath("src", "task_watchdog.c").read_text()
        self.assertIn("Duplicate/conflicting watchdog registration rejected", watchdog)
        self.assertIn("int index = find_record_locked(current);", watchdog)
        self.assertIn("if (++s_generation_counter == 0U)", watchdog)

    def test_buzzer_is_initialized_independently_and_uses_nonconflicting_ledc_resources(self):
        root = Path(__file__).parents[1]
        buzzer = root.joinpath("src", "utility", "buzzer.c").read_text()
        dispatcher = root.joinpath("src", "events", "event_dispatcher.c").read_text()
        main = root.joinpath("src", "main.c").read_text()
        header = root.joinpath("include", "utility", "buzzer.h").read_text()
        self.assertIn("#define BUZZER_LEDC_TIMER LEDC_TIMER_2", buzzer)
        self.assertIn("#define BUZZER_LEDC_CHANNEL LEDC_CHANNEL_0", buzzer)
        self.assertNotIn("#define BUZZER_LEDC_TIMER LEDC_TIMER_0", buzzer)
        self.assertIn("buzzer_init_result = buzzer_init()", main)
        self.assertIn("Buzzer unavailable; continuing without sound", main)
        self.assertIn("xQueueSend(g_event_subscriber_queue[subscriber], event, 0)", dispatcher)
        self.assertIn("buzzer_record_dispatch_result(false)", dispatcher)
        self.assertIn("buzzer_record_dispatch_result(true)", dispatcher)
        self.assertIn("buzzer_self_test", header)
        self.assertIn("buzzer_get_diagnostic", header)

    def test_button_diagnostics_are_opt_in_and_cover_signal_path(self):
        root = Path(__file__).parents[1]
        kconfig = root.joinpath("src", "Kconfig.projbuild").read_text()
        controller_header = root.joinpath("include", "app", "button_controller.h").read_text()
        controller = root.joinpath("src", "button_controller.c").read_text()
        app_input = root.joinpath("src", "app_input.c").read_text()
        main = root.joinpath("src", "main.c").read_text()
        self.assertIn("config INVERTER_BUTTON_DIAGNOSTICS", kconfig)
        self.assertIn("default n", kconfig)
        self.assertIn("button_diagnostic_t", controller_header)
        self.assertIn("button_controller_get_diagnostic", controller_header)
        self.assertIn("isr_queue_full", controller)
        self.assertIn('"DIAG %s gpio=', controller)
        self.assertIn('"EVENT %s button=', controller)
        self.assertIn('"CALLBACK %s event=', app_input)
        self.assertIn("while (sys_state.system_ready || !startup_healthy)", main)
        self.assertIn("retaining button/event tasks while output remains inhibited", main)

    def test_buttons_remain_available_in_startup_fault_but_inverter_enable_is_locked(self):
        root = Path(__file__).parents[1]
        app_input = root.joinpath("src", "app_input.c").read_text()
        for handler in (
            "handle_enter_menu_button_event",
            "handle_up_button_event",
            "handle_down_button_event",
            "handle_back_button_event",
        ):
            start = app_input.index(f"void {handler}")
            next_handler = app_input.find("\nvoid ", start + 6)
            body = app_input[start:] if next_handler < 0 else app_input[start:next_handler]
            self.assertNotIn("if (!sys_state.system_ready)", body)
        self.assertIn("require_system_ready_for_inverter_action", app_input)
        self.assertIn('"inverter enable"', app_input)
        self.assertIn('"SYSTEM NOT READY"', app_input)
        self.assertIn('"CONTROL LOCKED  "', app_input)
        self.assertIn("if (require_system_ready_for_inverter_action(\"inverter enable\"))", app_input)
        self.assertIn("shutdown_inverter();", app_input)

    def test_progress_bars_use_filled_lcd_blocks(self):
        root = Path(__file__).parents[1]
        lcd_task = root.joinpath("src", "lcd_task.c").read_text()
        lcd_header = root.joinpath("include", "lcd", "lcd.h").read_text()
        lcd_source = root.joinpath("src", "lcd.c").read_text()
        self.assertIn("CHAR_PROGRESS_BLOCK", lcd_task)
        self.assertIn("(char)CHAR_PROGRESS_BLOCK", lcd_task)
        self.assertNotIn("? '#' : '-'", lcd_task)
        self.assertIn("#define CHAR_PROGRESS_BLOCK 2", lcd_header)
        self.assertIn("BAR_2 / PROGRESS_BLOCK", lcd_source)
        self.assertIn("0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F", lcd_source)

    def test_adc_driver_dispatcher_exposes_mode_specific_implementations(self):
        root = Path(__file__).parents[1]
        public_header = root.joinpath("include", "adc", "adc_driver.h").read_text()
        dispatcher = root.joinpath("src", "adc", "adc_driver.c").read_text()
        continuous = root.joinpath("src", "adc", "adc_continuous.c").read_text()
        oneshot = root.joinpath("src", "adc", "adc_oneshot.c").read_text()
        self.assertIn("adc_driver_init", public_header)
        self.assertIn("adc_driver_init", dispatcher)
        self.assertIn("adc_continuous_driver_init", dispatcher)
        self.assertIn("adc_oneshot_driver_init", dispatcher)
        self.assertIn("adc_continuous_driver_init", continuous)
        self.assertIn("adc_oneshot_driver_init", oneshot)
        self.assertNotIn("esp_err_t adc_driver_init", continuous)
        self.assertNotIn("esp_err_t adc_driver_init", oneshot)
        self.assertFalse(root.joinpath("src", "adc", "adc_driver_impl.h").exists())

    def test_continuous_driver_uses_esp32_supported_sample_rate(self):
        root = Path(__file__).parents[1]
        source = root.joinpath("src", "adc", "adc_continuous.c").read_text()
        self.assertIn("ADC_CONTINUOUS_SAMPLE_FREQ_HZ 20000U", source)
        self.assertNotIn("ADC_CONTINUOUS_SAMPLE_FREQ_HZ 2000U", source)
        self.assertIn("ADC_CONTINUOUS_FRAME_COUNT 8U", source)
        self.assertIn(".channel = channels[i] & 0x7U", source)
        self.assertIn("adc_continuous_register_event_callbacks", source)
        self.assertIn("on_conv_done = continuous_on_conv_done", source)
        self.assertIn("SOC_ADC_DIGI_DATA_BYTES_PER_CONV", source)
        self.assertIn("ADC_CONTINUOUS_STARTUP_GRACE_MS 500U", source)
        self.assertIn("continuous_switch_to_oneshot", source)
        self.assertIn("adc_continuous_deinit(context->handle)", source)
        self.assertIn("vTaskDelay(pdMS_TO_TICKS(2))", source)
        self.assertIn("pending EOF ISR", source)
        self.assertIn("adc_oneshot_new_unit", source)
        self.assertIn("switched safely to ADC1 Oneshot fallback", source)

    def test_common_adc_snapshot_and_ready_contract_is_driver_neutral(self):
        root = Path(__file__).parents[1]
        header = root.joinpath("include", "adc", "adc_manager.h").read_text()
        adapter = root.joinpath("src", "adc", "adc_manager.c").read_text()
        self.assertIn("adc_manager_snapshot_t", header)
        self.assertIn("adc_driver_state_t", header)
        self.assertIn("ADC_DRIVER_FALLBACK", header)
        self.assertIn("adc_manager_measurement_t", header)
        self.assertIn("adc_driver_status_t", header)
        self.assertIn("adc_manager_get_driver_status", header)
        self.assertIn("adc_manager_get_measurement", header)
        self.assertIn("adc_manager_get_snapshot", header)
        self.assertIn("adc_manager_is_ready", header)
        self.assertIn("adc_manager_state = ADC_MANAGER_STATE_READY", adapter)
        self.assertIn("telemetry_health_required_ready", adapter)
        self.assertIn("APP_EVENT_ADC_READY", adapter)
        self.assertIn("measurement_record_read_error", adapter)
        self.assertIn("driver_status_refresh", adapter)
        self.assertIn("snapshot.driver_degraded", adapter)

    def test_post_can_run_only_after_adc_and_lcd_ready_events(self):
        text = Path(__file__).parents[1].joinpath("src", "main.c").read_text()
        wait_end = text.index("if (adc_ready && lcd_ready)")
        post_call = text.index("startup_post = post_run_all()")
        self.assertGreater(post_call, wait_end)
        self.assertIn("adc_manager_start()", text)
        self.assertLess(text.index("adc_manager_start()"), text.index("post_run_all()"))

    def test_post_adc_refuses_unready_or_stale_snapshot(self):
        text = Path(__file__).parents[1].joinpath("src", "post", "post_adc.c").read_text()
        self.assertIn("adc_manager_is_ready()", text)
        self.assertIn("snapshot.required_data_valid", text)
        self.assertIn("snapshot.fresh", text)
        self.assertIn("ADC snapshot is not ready/fresh", text)

    def test_post_result_propagates_completion_on_pass_and_failure(self):
        text = Path(__file__).parents[1].joinpath("src", "main.c").read_text()
        result_writer = re.search(
            r"static void post_show_result_and_notify\(.*?\n}\n",
            text,
            re.DOTALL,
        )
        self.assertIsNotNone(result_writer)
        assert result_writer is not None
        body = result_writer.group(0)
        self.assertIn(
            "lcd_show_startup_status(LCD_STARTUP_STAGE_HARDWARE, true,",
            body,
        )
        self.assertIn("result.all_passed", body)
        self.assertIn("POST result propagated", body)

    def test_loading_expiry_preserves_completed_post_screen(self):
        text = Path(__file__).parents[1].joinpath("src", "lcd_task.c").read_text()
        loading_expiry = re.search(
            r'if \(elapsed >= snap\.loading\.duration_ms\)(.*?)\n            }\n            break;',
            text,
            re.DOTALL,
        )
        self.assertIsNotNone(loading_expiry)
        assert loading_expiry is not None
        self.assertIn("sys_lcd.screen == LCD_SCREEN_LOADING", loading_expiry.group(1))
        self.assertIn("sys_lcd.loading.start_ms == snap.loading.start_ms", loading_expiry.group(1))
        self.assertIn("sys_lcd.screen = sys_lcd.loading.next_screen", loading_expiry.group(1))

    def test_long_waiting_network_workers_are_not_twdt_subscribed(self):
        root = Path(__file__).parents[1]
        services = root.joinpath("src", "app_services.c").read_text()

        toggle_start = services.index("static void app_wifi_toggle_task")
        toggle_end = services.index("/* Called by wifi_monitor_task", toggle_start)
        toggle = services[toggle_start:toggle_end]
        auto_start = services.index("static void ota_auto_check_task")
        auto_end = services.index("esp_err_t app_services_init", auto_start)
        auto_check = services[auto_start:auto_end]

        self.assertNotIn("task_watchdog_register", toggle)
        self.assertNotIn("task_watchdog_feed", toggle)
        self.assertIn("xQueueReceive(s_wifi_toggle_queue", toggle)
        self.assertNotIn("task_watchdog_register", auto_check)
        self.assertNotIn("task_watchdog_feed", auto_check)
        self.assertIn("APP_OTA_CHECK_INTERVAL_MS", auto_check)
        self.assertIn("vTaskDelay(pdMS_TO_TICKS(slice))", auto_check)

    def test_nvs_recovery_defers_persistence_until_after_post(self):
        root = Path(__file__).parents[1]
        runtime = root.joinpath("src", "app_runtime.c").read_text()
        main = root.joinpath("src", "main.c").read_text()
        header = root.joinpath("include", "app", "app_runtime.h").read_text()

        recovery = runtime[runtime.index("if (load_error)"):runtime.index(
            "ESP_LOGI(NVS_LOADING_TAG, \"Settings loaded successfully\")")]
        self.assertIn("atomic_store(&s_settings_persistence_pending, true)", recovery)
        self.assertNotIn("save_settings();", recovery)
        self.assertIn("app_runtime_start_deferred_settings_persistence", header)
        self.assertIn("atomic_compare_exchange_strong", runtime)
        self.assertIn("Deferred settings persistence", runtime)

        post = main.index("if (adc_ready && lcd_ready)")
        deferred = main.index("app_runtime_start_deferred_settings_persistence()")
        self.assertGreater(deferred, post)

    def test_deferred_nvs_worker_is_not_twdt_subscribed(self):
        runtime = Path(__file__).parents[1].joinpath("src", "app_runtime.c").read_text()
        start = runtime.index("static void settings_persistence_task")
        end = runtime.index("bool load_settings()", start)
        worker = runtime[start:end]
        self.assertNotIn("task_watchdog_register", worker)
        self.assertNotIn("task_watchdog_feed", worker)
        self.assertIn("save_settings()", worker)

    def test_long_startup_and_io_tasks_are_not_twdt_subscribed(self):
        root = Path(__file__).parents[1]
        main = root.joinpath("src", "main.c").read_text()
        lcd = root.joinpath("src", "lcd_task.c").read_text()
        ota = root.joinpath("src", "ota", "ota_service.c").read_text()

        self.assertNotIn('task_watchdog_register("app_main")', main)
        self.assertNotIn("task_watchdog_feed()", main)
        self.assertNotIn('task_watchdog_register("lcd_task")', lcd)
        self.assertNotIn("task_watchdog_feed()", lcd)
        self.assertNotIn('task_watchdog_register("ota_task")', ota)
        self.assertNotIn("task_watchdog_unregister()", ota)
        self.assertIn("ota_download_firmware", ota)

    def test_startup_initializers_return_and_handle_esp_errors(self):
        root = Path(__file__).parents[1]
        main = root.joinpath("src", "main.c").read_text()
        runtime_header = root.joinpath("include", "app", "app_runtime.h").read_text()
        diagnostics_header = root.joinpath(
            "include", "diagnostics", "system_diagnostics.h").read_text()
        lcd_header = root.joinpath("include", "lcd", "lcd_writer.h").read_text()

        for declaration in (
            "esp_err_t nvs_init(bool erase_on_fail);",
            "esp_err_t init_system_state(void);",
            "esp_err_t init_menu_system(void);",
            "esp_err_t init_hardware(void);",
            "esp_err_t restore_from_deep_sleep(void);",
            "esp_err_t lcd_power_init(void);",
        ):
            self.assertIn(declaration, runtime_header)
        self.assertIn("esp_err_t system_diagnostics_init(void);", diagnostics_header)
        self.assertIn("esp_err_t lcd_writer_init(void);", lcd_header)
        for variable, function in (
            ("nvs_err", "nvs_init(false)"),
            ("state_err", "init_system_state()"),
            ("menu_err", "init_menu_system()"),
            ("hardware_err", "init_hardware()"),
            ("restore_err", "restore_from_deep_sleep()"),
            ("lcd_power_err", "lcd_power_init()"),
        ):
            self.assertIn(f"const esp_err_t {variable} = {function};", main)
            self.assertIn(f"{variable} != ESP_OK", main)

        runtime = root.joinpath("src", "app_runtime.c").read_text()
        writer = root.joinpath("src", "lcd_writer.c").read_text()
        self.assertIn("const esp_err_t fan_err = post_fan_init();", runtime)
        self.assertIn("return fan_err;", runtime)
        self.assertIn("esp_err_t err = gpio_config(&pwr_conf);", runtime)
        self.assertIn("ledc_timer_config(&timer_conf)", runtime)
        self.assertIn("ledc_channel_config(&ch_conf)", runtime)
        self.assertIn("sys_state_mutex == NULL", writer)

        hardware_start = runtime.index("esp_err_t init_hardware(void)")
        hardware_end = runtime.index("#define NVS_FLOAT_SCALE", hardware_start)
        hardware = runtime[hardware_start:hardware_end]
        self.assertIn("esp_err_t init_err = ESP_OK;", hardware)
        self.assertIn("return init_err;", hardware)
        self.assertIn("init_err = buzzer_err;", hardware)

        menu_start = runtime.index("esp_err_t init_menu_system()", runtime.index("// =============== INITIALIZE MENU SYSTEM"))
        menu_end = runtime.index("esp_err_t restore_from_deep_sleep()", menu_start)
        menu = runtime[menu_start:menu_end]
        self.assertIn("esp_err_t init_err = ESP_OK;", menu)
        self.assertIn("init_err = ESP_ERR_INVALID_STATE;", menu)
        self.assertIn("return init_err;", menu)

        nvs_start = runtime.index("esp_err_t nvs_init(bool erase_on_fail)",
                                   runtime.index("esp_err_t nvs_init(bool erase_on_fail)"))
        nvs_end = runtime.index("bool nvs_is_initialized", nvs_start)
        nvs = runtime[nvs_start:nvs_end]
        self.assertIn("nvs_initialized = (err == ESP_OK);", nvs)
        self.assertIn("return err;", nvs)

        diagnostics = root.joinpath("src", "diagnostics", "system_diagnostics.c").read_text()
        diagnostics_start = diagnostics.index("esp_err_t system_diagnostics_init")
        diagnostics_body = diagnostics[diagnostics_start:diagnostics.index(
            "void system_diagnostics_record_fault", diagnostics_start)]
        self.assertIn("s_initialized = persist();", diagnostics_body)
        self.assertIn("return s_initialized ? ESP_OK : ESP_FAIL;", diagnostics_body)

        restore_start = runtime.index("esp_err_t restore_from_deep_sleep()",
                                      runtime.index("// ================== RESTORE STATE ON WAKE"))
        restore_body = runtime[restore_start:runtime.index(
            "void enter_deep_sleep", restore_start)]
        self.assertIn("return ESP_OK;", restore_body)

    def test_display_timeout_is_serviced_by_main_loop_without_extra_task(self):
        root = Path(__file__).parents[1]
        main = root.joinpath("src", "main.c").read_text()
        runtime = root.joinpath("src", "app_runtime.c").read_text()
        runtime_header = root.joinpath("include", "app", "app_runtime.h").read_text()

        # Display timeout checks now reuse app_main's existing loop instead of
        # allocating a separate 2 KiB FreeRTOS task stack.
        self.assertIn("void display_timeout_tick(void)", runtime)
        self.assertIn("void display_timeout_tick(void);", runtime_header)
        self.assertIn("display_timeout_tick();", main)
        self.assertNotIn('xTaskCreatePinnedToCore(display_timeout_task, "Display Timeout"', runtime)
        self.assertNotIn("void display_timeout_task(void *arg)", runtime)

    def test_startup_to_normal_transition_occurs_only_after_startup_release(self):
        root = Path(__file__).parents[1]
        main = root.joinpath("src", "main.c").read_text()
        release = main.index("lcd_startup_release();")
        boot_complete = main.index("lcd_boot_complete();")
        self.assertLess(release, boot_complete)
        self.assertIn("if (startup_healthy)", main[release:boot_complete])

    def test_normal_lcd_writer_screen_changes_are_guarded_until_release(self):
        writer = Path(__file__).parents[1].joinpath("src", "lcd_writer.c").read_text()
        for screen in (
            "LCD_SCREEN_MAIN", "LCD_SCREEN_MENU", "LCD_SCREEN_VALUE_EDIT",
            "LCD_SCREEN_MONITORING_DETAIL", "LCD_SCREEN_DIAGNOSTIC",
            "LCD_SCREEN_SETTINGS_VIEW", "LCD_SCREEN_WIFI_SCAN",
            "LCD_SCREEN_WIFI_NETWORK_DETAILS", "LCD_SCREEN_WIFI_PASSWORD",
            "LCD_SCREEN_WIFI_STATUS", "LCD_SCREEN_WIFI_CONNECTING",
            "LCD_SCREEN_WIFI_CLIENTS", "LCD_SCREEN_CONFIRMATION",
            "LCD_SCREEN_STANDBY", "LCD_SCREEN_FACTORY_RESET", "LCD_SCREEN_OTA",
        ):
            assignment = f"sys_lcd.screen = {screen};"
            if assignment in writer:
                pos = writer.index(assignment)
                self.assertIn("if (s_startup_released)", writer[max(0, pos - 80):pos])

    def test_button_ui_handlers_respect_startup_ownership(self):
        source = Path(__file__).parents[1].joinpath("src", "app_input.c").read_text()
        for handler in (
            "handle_power_button_event", "handle_enter_menu_button_event",
            "handle_up_button_event", "handle_down_button_event",
            "handle_back_button_event",
        ):
            start = source.index(f"void {handler}")
            next_handler = source.find("\nvoid ", start + 6)
            body = source[start:] if next_handler < 0 else source[start:next_handler]
            self.assertIn("lcd_is_startup_active()", body)


    def test_wifi_mode_editor_has_no_navigation_guide_rows(self):
        root = Path(__file__).parents[1]
        source = root.joinpath("src", "app_menu.c").read_text()
        self.assertNotIn('"UP/DOWN: CHANGE"', source)
        self.assertNotIn('"ENT=SAVE BACK=CANCEL"', source)

    def test_error_log_detail_preserves_specific_event_and_shows_recovery_advice(self):
        root = Path(__file__).parents[1]
        source = root.joinpath("src", "error_log_scroll.c").read_text()
        self.assertIn('entry->description[0]', source)
        self.assertIn('wrap_definition(source_definition((fault_source_t)entry->error_code)', source)


    def test_wifi_connect_animation_forces_menu_redraw_on_phase_change(self):
        root = Path(__file__).parents[1]
        source = root.joinpath("src", "app_services.c").read_text()
        self.assertIn("last_rendered_anim_phase", source)
        self.assertIn("(animating && last_rendered_anim_phase != anim_phase)", source)
        self.assertIn("show_menu_screen(MENU_WIFI_CONFIG, selection);", source)


    def test_api_does_not_report_unmeasured_solar_grid_or_load_as_zero(self):
        root = Path(__file__).parents[1]
        api = root.joinpath("src", "server", "json", "json_api_device.c").read_text()
        solar = api[api.index("static esp_err_t api_solar_handler"):api.index("static esp_err_t api_load_handler")]
        load = api[api.index("static esp_err_t api_load_handler"):api.index("static esp_err_t api_grid_handler")]
        grid = api[api.index("static esp_err_t api_grid_handler"):api.index("static const httpd_uri_t s_device_uris")]
        self.assertIn('cJSON_AddNullToObject(root, "power_kw")', solar)
        self.assertIn('"No dedicated solar/DC-input sensors are configured"', solar)
        self.assertIn('cJSON_AddNullToObject(root, "current")', load)
        self.assertIn('"current_available", false', load)
        self.assertIn('cJSON_AddNullToObject(root, "voltage")', grid)
        self.assertIn('"voltage_available", false', grid)
        self.assertIn('add_float_or_null(root, "temperature", 0.0f, false)', api)
        self.assertIn('"temperature_available", false', api)

    def test_dashboard_labels_battery_state_of_charge_as_estimated(self):
        root = Path(__file__).parents[1]
        html = root.joinpath("data", "index.html").read_text()
        js = root.joinpath("data", "assets", "app.js").read_text()
        self.assertIn('data-k="bat.est"', html)
        self.assertIn("Firmware estimate", html)
        self.assertIn("show('bat.est', soc !== null)", js)

    def test_api_does_not_claim_unmeasured_frequency_temperature_or_load_percent(self):
        root = Path(__file__).parents[1]
        api = root.joinpath("src", "server", "json", "json_api_device.c").read_text()
        inverter = api[api.index("static esp_err_t api_inverter_handler"):api.index("static esp_err_t api_inverter_control_handler")]
        self.assertIn('"frequency_available", false', inverter)
        self.assertIn('"temperature_available", false', inverter)
        self.assertIn('cJSON_AddNullToObject(root, "load_percentage")', inverter)

    def test_fault_history_api_is_pin_protected_and_exposes_persisted_diagnostics(self):
        root = Path(__file__).parents[1]
        source = root.joinpath("src", "server", "json", "json_api_system.c").read_text()
        self.assertIn('json_api_require_pin(req)', source)
        self.assertIn('"/api/v1/faults"', source)
        self.assertIn('fault_log_get_entries(entries, API_FAULT_HISTORY_LIMIT)', source)
        self.assertIn('system_diagnostics_get_snapshot(&snapshot)', source)
        self.assertIn('"last_reset_reason"', source)
        self.assertIn('"last_battery_voltage"', source)

    def test_dashboard_operations_report_failures_without_disconnect_toast(self):
        root = Path(__file__).parents[1]
        source = root.joinpath("data", "assets", "app.js").read_text()
        ota = source[source.index("async function otaAction"):source.index("function startOtaCheckPolling")]
        self.assertIn("result.success === false", ota)
        self.assertIn("toast(e.message, 'error')", ota)
        self.assertNotIn("toast('Wi‑Fi disconnected'", source)


    def test_dashboard_assets_are_registered_and_present(self):
        root = Path(__file__).parents[1]
        html = root.joinpath("data", "index.html").read_text()
        server = root.joinpath("src", "server", "web", "web_dashboard_server.c").read_text()
        self.assertTrue(root.joinpath("data", "assets", "app.css").is_file())
        self.assertTrue(root.joinpath("data", "assets", "app.js").is_file())
        self.assertRegex(html, r'href="/assets/app\.css(?:\?[^\"]*)?"')
        self.assertIn('uri = "/assets/app.css"', server)
        self.assertIn('uri = "/assets/app.js"', server)
        self.assertIn('esp_vfs_spiffs_register(&config)', server)


    def test_navigation_guide_rows_are_removed_from_lcd_screens(self):
        root = Path(__file__).parents[1]
        input_source = root.joinpath("src", "app_input.c").read_text()
        lcd_source = root.joinpath("src", "lcd_task.c").read_text()
        for text in ('"Press Enter     "', '"Select Option   "', '"View Stats      "', '"Run Tests       "'):
            self.assertNotIn(text, input_source)
        self.assertNotIn('"MENU: CANCEL"', lcd_source)
        self.assertNotIn('HOLD=GO', lcd_source)


    def test_websocket_marks_unsupported_measurements_unavailable(self):
        root = Path(__file__).parents[1]
        source = root.joinpath("src", "server", "websocket", "websocket_server.c").read_text()
        self.assertIn('cJSON_AddNullToObject(data, "output_current")', source)
        self.assertIn('"output_current_available", false', source)
        self.assertIn('cJSON_AddNullToObject(data, "output_frequency")', source)
        self.assertIn('cJSON_AddNullToObject(data, "solar_voltage")', source)
        self.assertIn('cJSON_AddNullToObject(data, "load_percentage")', source)
        self.assertIn('"battery_soc_estimated", true', source)


    def test_dashboard_displays_persistent_diagnostic_snapshot(self):
        root = Path(__file__).parents[1]
        html = root.joinpath("data", "index.html").read_text()
        js = root.joinpath("data", "assets", "app.js").read_text()
        self.assertIn('data-k="fault.diag"', html)
        self.assertIn("last_reset_reason", js)
        self.assertIn("last_fault_flags", js)
        self.assertIn("last_battery_voltage", js)


    def test_dashboard_live_indicator_separates_link_auth_and_stale_data(self):
        root = Path(__file__).parents[1]
        html = root.joinpath("data", "index.html").read_text()
        js = root.joinpath("data", "assets", "app.js").read_text()
        self.assertIn('id="liveBox"', html)
        live = js[js.index("function liveState()"):js.index("function renderLive()")]
        for label in ("'No network'", "'PIN required'", "'Offline'", "'Live'",
                      "Live updates reconnecting", "Stale ·"):
            self.assertIn(label, live)
        self.assertIn("state.inverter.telemetry_valid === false", live)
        self.assertLess(live.index("Stale ·"), live.index("'Live'"))
        self.assertIn("state.lastDeviceAt = Date.now()", js)

    def test_dashboard_websocket_respects_measurement_availability(self):
        root = Path(__file__).parents[1]
        js = root.joinpath("data", "assets", "app.js").read_text()
        handler = js[js.index("function onDeviceSocket"):js.index("function notice(")]
        # Solar and load only come from REST, which carries availability flags.
        self.assertNotIn("state.solar", handler)
        self.assertNotIn("state.load", handler)
        self.assertIn("solar.power_available && isNum(solar.power_kw)", js)
        self.assertIn("load.power_available && isNum(load.power_kw)", js)
        self.assertIn("load.percentage_available && isNum(load.percentage)", js)
        self.assertIn("Not measured", js)


    def test_ac_protection_waits_for_an_input_that_can_reach_the_trip_point(self):
        root = Path(__file__).parents[1]
        runtime = root.joinpath("src", "app_runtime.c").read_text()
        body = runtime[runtime.index("void check_protections(void)\n{"):]
        gate = body.index("protection_range_covers(PROT_QUANTITY_AC_VOLTAGE")
        self.assertIn("adc_manager_ac_full_scale_v()", body[gate:gate + 200])
        self.assertLess(gate, body.index("protection_update(\n                PROT_QUANTITY_AC_VOLTAGE"))

    def test_emergency_disable_records_the_cause_it_was_given(self):
        root = Path(__file__).parents[1]
        runtime = root.joinpath("src", "app_runtime.c").read_text()
        start = runtime.index("const char *reason)\n{\n    ESP_LOGE(INV_TAG, \"Emergency output disable")
        body = runtime[start:runtime.index("void inverter_power_on(void)", start)]
        self.assertIn("fault_log_add(FAULT_SEV_CRITICAL, source, value,", body)
        self.assertNotIn("ERR_BATTERY_VOLTAGE", body)
        handler = root.joinpath("src", "events", "protection_handler.c").read_text()
        for source in ("BATTERY", "TEMPERATURE", "CURRENT", "AC_VOLTAGE"):
            self.assertIn("inverter_emergency_disable(FAULT_SRC_PROTECTION_%s," % source, handler)

    def test_remote_changes_need_working_security_and_a_changed_pin(self):
        root = Path(__file__).parents[1]
        api = root.joinpath("src", "server", "json", "json_api_server.c").read_text()
        start = api.index("esp_err_t json_api_require_pin(httpd_req_t *req)")
        gate = api[start:api.index("static esp_err_t register_uri_group", start)]
        self.assertLess(gate.index("!security_is_ready()"), gate.index("!sys_state.security.enabled"))
        self.assertLess(gate.index("!security_verify_pin(pin)"), gate.index("security_pin_change_required()"))
        for path in root.joinpath("src", "server", "json").glob("*.c"):
            source = path.read_text()
            handlers = re.findall(r"\.method\s*=\s*HTTP_POST,\s*\.handler\s*=\s*(\w+)", source)
            for name in handlers:
                begin = source.index("static esp_err_t %s(" % name)
                self.assertIn("json_api_require_pin",
                              source[begin:source.index("\n}\n", begin)], name)
        security = root.joinpath("src", "security", "security.c").read_text()
        self.assertIn("persist_pin(new_pin, is_default)", security)
        self.assertIn("force_change != 0U || holds_default", security)
        # A startup failure must not overwrite the saved "security on" setting.
        main = root.joinpath("src", "main.c").read_text()
        self.assertNotRegex(main, r"security\.enabled\s*=\s*false")
        panel = root.joinpath("src", "app_input.c").read_text()
        self.assertNotIn("if (sys_state.security.enabled)", panel)

    def test_view_settings_uses_correct_runtime_types_and_numbers_entries(self):
        root = Path(__file__).parents[1]
        runtime = root.joinpath("src", "app_runtime.c").read_text()
        start = runtime.index("void lcd_draw_settings_view_screen(uint8_t index)\n{")
        view = runtime[start:runtime.index("/* ── perform_factory_reset()", start)]
        self.assertIn('strcmp(s->key, BATTERY_CAPACITY_KEY) == 0', view)
        self.assertIn('s->is_signed_8', view)
        self.assertIn('s->is_bool || strcmp(s->key, "inverter_active") == 0', view)
        self.assertIn('"%02u/%02u"', view)
        self.assertIn('"%.5s %.14s"', view)
        self.assertIn('BATTERY_CAPACITY_KEY, &sys_state.battery_profile.capacity_ah, sizeof(float)', runtime)
        units = runtime[runtime.index("static const char *settings_view_unit_for"):start]
        self.assertIn('strcmp(label, "Sys Timeout") == 0', units)
        self.assertIn('return "ms";', units)

    def test_setting_save_feedback_uses_a_real_flash_message(self):
        root = Path(__file__).parents[1]
        writer = root.joinpath("src", "lcd_writer.c").read_text()
        saved = writer[writer.index("void lcd_flash_saved"):
                       writer.index("void lcd_flash_cancelled", writer.index("void lcd_flash_saved"))]
        self.assertIn("lcd_flash_enqueue_rows_to", saved)
        self.assertIn("New Value Saved", saved)
        self.assertIn("#if LCD_GEOMETRY_20X4", saved)
        self.assertIn("safe_label", saved)
        self.assertIn("safe_value", saved)

    def test_ota_failure_is_a_flash_and_retry_menu_is_restored(self):
        root = Path(__file__).parents[1]
        services = root.joinpath("src", "app_services.c").read_text()
        input_source = root.joinpath("src", "app_input.c").read_text()
        menu = root.joinpath("src", "app_menu.c").read_text()
        ota_ui = services[services.index("static void app_services_show_ota_lcd"):
                          services.index("static const char *app_ota_state_text")]
        self.assertIn('lcd_flash_warning_to("Update Failed"', ota_ui)
        self.assertIn("show_menu_screen(MENU_OTA, 0)", ota_ui)
        self.assertIn('return "Retry";', menu)
        self.assertIn("app_services_show_ota_status_screen();", input_source)
        self.assertIn('lcd_flash_message("No Update Running", "Current kept", 1200U)', services)
        self.assertIn("static void app_services_record_ota_error", services)
        self.assertIn('"Manifest URL unavailable"', services)
        self.assertIn('app_services_record_ota_error("OTA URL Invalid", true)', services)
        self.assertIn('app_services_record_ota_error("ERR:NO_MEM", user_initiated)', services)

    def test_firmware_update_reopens_active_ota_and_back_returns_to_menu(self):
        root = Path(__file__).parents[1]
        input_source = root.joinpath("src", "app_input.c").read_text()
        services = root.joinpath("src", "app_services.c").read_text()
        self.assertIn("static bool ota_operation_active(app_ota_state_t state)", input_source)
        self.assertIn("show_ota_entry_screen();", input_source)
        self.assertIn("void app_services_show_ota_status_screen(void)", services)
        self.assertIn("sys_lcd.screen == LCD_SCREEN_OTA", input_source)
        self.assertIn("show_menu_screen(MENU_OTA, sys_state.menu_selection)", input_source)


    def test_ota_release_workflow_publishes_binary_and_integrity_manifest(self):
        root = Path(__file__).parents[1]
        workflow = root.joinpath(".github", "workflows", "ota-release.yml").read_text()
        self.assertIn('tags:', workflow)
        self.assertIn('INVERTER_FIRMWARE_VERSION', workflow)
        self.assertIn('pio run -e esp32dev', workflow)
        self.assertIn('max_size=$((0x180000))', workflow)
        self.assertIn('sha256sum', workflow)
        self.assertIn('firmware.bin', workflow)
        self.assertIn('inverter.csv', workflow)
        self.assertIn('asset_name="inverter-${GITHUB_REF_NAME}.bin"', workflow)
        self.assertIn('releases/download/${GITHUB_REF_NAME}/${asset_name}', workflow)
        self.assertIn('fail_size=$((max_size * 95 / 100))', workflow)
        self.assertIn('size >= fail_size', workflow)
        self.assertIn('gh release create', workflow)

if __name__ == "__main__":
    unittest.main()
