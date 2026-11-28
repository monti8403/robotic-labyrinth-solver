# Changelog: `Labirinto_ESP32 e0r0` -> `e0r2`

**Contract compatibility:** Preserves **Contract A v1.0** (`?`, `A`, `P`, `S <us0> <us1> [seq]`, `T <roll> <pitch> [seq]`, `READY`, `IK ok`, `CFG`, `TEL`, `ACK`, `WD`, `OK`, `ERR`) and **Contract B v1.0** without breaking host code.

## Fixes & Improvements
1. **Issue #1 Fixed — Non-blocking ESP-IDF LEDC (`driver/ledc.h`):**
   - Replaced Arduino's `ledcAttach()`/`ledcWrite()`/`ledcDetach()` (which blocked ~40 ms per update on ESP32 Arduino core 3.3.12) with direct ESP-IDF low-speed LEDC calls (`ledc_timer_config`, `ledc_channel_config`, `ledc_set_duty` + `ledc_update_duty`, `ledc_stop`).
   - Added `scriviPwm(i, us, forza)` change-detection guard so LEDC registers are only written when `us` changes.
2. **Issue #2 Fixed — Direct Step Response in `S` and `T` Modes:**
   - Removed the slow `10 µs/step` ramp from normal `S` and `T` commands so MG945 servos move immediately to target without getting stuck in static friction (`150–170 µs` micro-step deadband observed in `e0r0`).
   - `ACK <seq> <t_ms>` is emitted immediately upon applying the new PWM duty.
   - Retained the gentle `500 µs/s` ramp **exclusively** for safety return to neutral when the `500 ms` watchdog triggers.
3. **Provisional `US_PER_GRADO` Update:**
   - Updated placeholder from `10.0` to `11.1 µs/deg` (consistent with `~45°` sweep per `+500 µs` measured on bench); `TARATURA_MISURATA` remains `false` until mounted platform calibration (`NEUTRO_US`, `VERSO`, `MIN_US`, `MAX_US`) is completed.
4. **Updated Bench Tool (`Cursori_labirinto.py`):**
   - Default port set to `COM7` and `--prova` Step 4 updated to validate immediate `ACK` + direct jump behavior.
