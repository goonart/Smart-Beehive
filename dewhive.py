"""
==============================================================================
  SMART BEEHIVE MONITOR — Richford, VT (Phase 1, single-aperture pod)

  Hardware:
    - Adafruit ESP32-S3 Feather, 4MB flash + 2MB PSRAM (#5477)
    - Adafruit AHT20 temp/humidity sensor (STEMMA QT, addr 0x38)
    - Adafruit MPR121 cap-touch (STEMMA QT, addr 0x5A) — OPTIONAL/Phase 2
    - LiPo battery in insulated pod cavity
    - PETG pod mounted to north back wall with 48mm aperture at brood zone

  Phase 1 scope:
    - AHT20 reads hive air through the aperture (always)
    - MPR121 is wired on I2C but pad geometry is TBD
      → Firmware checks if MPR121 is present. If yes and pads show signal,
        it publishes cluster data. If no or pads unwired, it skips cleanly.
    - Publishes temp + humidity to Adafruit IO over WiFi.

  Deep-sleep cycle: wake, sample, publish, sleep WAKE_INTERVAL_S.

  Author:  Art Lishchenko
  Python:  CircuitPython 9.x
==============================================================================
"""

import os
import time
import board
import alarm
import wifi
import socketpool
import ssl

import adafruit_ahtx0
import adafruit_minimqtt.adafruit_minimqtt as MQTT

# ── Config from settings.toml ───────────────────────────────────────────────
SSID      = os.getenv("CIRCUITPY_WIFI_SSID")
PASSWORD  = os.getenv("CIRCUITPY_WIFI_PASSWORD")
AIO_USER  = os.getenv("AIO_USERNAME")
AIO_KEY   = os.getenv("AIO_KEY")
HIVE_ID   = os.getenv("HIVE_ID", "richford-hive-1")

# ── Tuning ──────────────────────────────────────────────────────────────────
WAKE_INTERVAL_S       = 60     # 1 min for demo; raise to 600 for deployment
FAST_SAMPLE_S         = 30     # if MPR121 present, sample this long
FAST_SAMPLE_HZ        = 50

# MPR121 — up to 12 zones, but we publish only those that produce signal.
# Set MPR121_ACTIVE_PADS to the list of pads you've actually wired.
# Empty list = MPR121 scanning skipped entirely.
MPR121_ACTIVE_PADS    = []     # e.g. [0, 1, 2] once you wire pads

CLUSTER_EMA_A         = 0.02
SPIKE_HP_WINDOW       = 5
SPIKE_THRESHOLD       = 80
SPIKE_MIN_GAP_MS      = 50

BASELINE_MAGIC        = 0xBEE5

# ── MPR121 raw driver (only instantiated if MPR121_ACTIVE_PADS is set) ─────
MPR121_ADDR        = 0x5A
MPR121_SOFTRESET   = 0x80
MPR121_ECR         = 0x5E
MPR121_CONFIG1     = 0x5C
MPR121_CONFIG2     = 0x5D
MPR121_FILTDATA_0L = 0x04
MPR121_BASELINE_0  = 0x1E


class MPR121Raw:
    def __init__(self, i2c, address=MPR121_ADDR):
        self._i2c = i2c
        self._addr = address
        self._reset()

    def _write(self, reg, val):
        while not self._i2c.try_lock():
            pass
        try:
            self._i2c.writeto(self._addr, bytes([reg, val]))
        finally:
            self._i2c.unlock()

    def _read(self, reg, n):
        while not self._i2c.try_lock():
            pass
        try:
            buf = bytearray(n)
            self._i2c.writeto_then_readfrom(self._addr, bytes([reg]), buf)
            return buf
        finally:
            self._i2c.unlock()

    def _reset(self):
        self._write(MPR121_SOFTRESET, 0x63)
        time.sleep(0.01)
        self._write(MPR121_ECR, 0x00)
        self._write(MPR121_CONFIG1, 0x10)
        self._write(MPR121_CONFIG2, 0x20)
        self._write(MPR121_ECR, 0x8F)
        time.sleep(0.05)

    def filtered(self, n=12):
        raw = self._read(MPR121_FILTDATA_0L, n * 2)
        return [raw[i*2] | (raw[i*2+1] << 8) for i in range(n)]

    def chip_baseline(self, n=12):
        raw = self._read(MPR121_BASELINE_0, n)
        return [b << 2 for b in raw]


def probe_mpr121(i2c):
    """Return MPR121Raw instance if the chip responds, else None."""
    try:
        while not i2c.try_lock():
            pass
        try:
            present = MPR121_ADDR in i2c.scan()
        finally:
            i2c.unlock()
        if not present:
            return None
        return MPR121Raw(i2c)
    except Exception as e:
        print("MPR121 probe failed:", e)
        return None


# ── Baseline persistence across deep-sleep ──────────────────────────────────
def load_baseline(n_pads):
    mem = alarm.sleep_memory
    if len(mem) < 2 + n_pads * 2:
        return None
    magic = mem[0] | (mem[1] << 8)
    if magic != BASELINE_MAGIC:
        return None
    return [mem[2 + i*2] | (mem[2 + i*2 + 1] << 8) for i in range(n_pads)]


def save_baseline(baseline):
    mem = alarm.sleep_memory
    mem[0] = BASELINE_MAGIC & 0xFF
    mem[1] = (BASELINE_MAGIC >> 8) & 0xFF
    for i, v in enumerate(baseline):
        v = int(v) & 0xFFFF
        mem[2 + i*2]     = v & 0xFF
        mem[2 + i*2 + 1] = (v >> 8) & 0xFF


# ── MPR121 fast sampling (only called if pads are active) ──────────────────
def fast_sample_pads(mpr, pads, seconds, hz, baseline):
    if baseline is None:
        chip_base = mpr.chip_baseline()
        baseline = [chip_base[p] for p in pads]

    period_s = 1.0 / hz
    end_time = time.monotonic() + seconds
    n = len(pads)

    sums = [0.0] * n
    counts = 0
    rolling = [[] for _ in range(n)]
    spike_counts  = [0] * n
    spike_peak    = [0] * n
    last_spike_ms = [0] * n

    while time.monotonic() < end_time:
        t0 = time.monotonic()
        full = mpr.filtered()
        vals = [full[p] for p in pads]
        now_ms = int(t0 * 1000)

        for i, v in enumerate(vals):
            sums[i] += v
            rolling[i].append(v)
            if len(rolling[i]) > SPIKE_HP_WINDOW:
                rolling[i].pop(0)
            hp_ref = sum(rolling[i]) / len(rolling[i])
            deviation = hp_ref - v
            if (deviation > SPIKE_THRESHOLD
                    and (now_ms - last_spike_ms[i]) > SPIKE_MIN_GAP_MS):
                spike_counts[i] += 1
                if deviation > spike_peak[i]:
                    spike_peak[i] = int(deviation)
                last_spike_ms[i] = now_ms

        counts += 1
        elapsed = time.monotonic() - t0
        if elapsed < period_s:
            time.sleep(period_s - elapsed)

    cluster_mean = [s / counts for s in sums] if counts else [0] * n
    new_baseline = [
        (1 - CLUSTER_EMA_A) * baseline[i] + CLUSTER_EMA_A * cluster_mean[i]
        for i in range(n)
    ]
    cluster_delta = [new_baseline[i] - cluster_mean[i] for i in range(n)]
    return new_baseline, cluster_delta, spike_counts, spike_peak


# ── Publish ─────────────────────────────────────────────────────────────────
def connect_wifi():
    wifi.radio.connect(SSID, PASSWORD)
    return socketpool.SocketPool(wifi.radio)


# ── Dew point & alert logic ─────────────────────────────────────────────────
def dew_point_c(temp_c, rh):
    """
    Magnus formula for dew point.
    Accurate to ~0.4°C for 0-60°C, 1-100% RH — plenty for hive monitoring.
    """
    # Guard against bad sensor reads
    if rh <= 0 or rh >= 100 or temp_c < -40 or temp_c > 85:
        return temp_c  # treat as no spread → triggers alert naturally
    import math
    a, b = 17.625, 243.04
    gamma = (a * temp_c) / (b + temp_c) + math.log(rh / 100.0)
    return (b * gamma) / (a - gamma)


def classify_alert(temp_c, rh, dew_c):
    """
    Returns one of: 'ok', 'watch', 'alert', 'emergency'.
    Based on single-sample physics — time-based patterns (e.g. sustained high
    humidity) are better handled on the Adafruit IO / iOS side with trigger
    rules that look at history.
    """
    spread = temp_c - dew_c

    # EMERGENCY — condensation is imminent or happening
    if rh >= 95:
        return "emergency", "Humidity ≥95% — condensation forming now"
    if spread < 1.0:
        return "emergency", f"Dew point spread {spread:.1f}°C — raining in hive"
    if temp_c < 5.0:
        return "emergency", f"Internal temp {temp_c:.1f}°C — cluster failing"

    # ALERT — urgent, check the hive
    if rh >= 85:
        return "alert", f"Humidity {rh:.0f}% — high condensation risk"
    if spread < 3.0:
        return "alert", f"Dew point spread {spread:.1f}°C — walls may condense"

    # WATCH — elevated but not urgent
    if rh >= 75:
        return "watch", f"Humidity {rh:.0f}% — trending high"
    if spread < 5.0:
        return "watch", f"Dew point spread {spread:.1f}°C — monitor"
    if temp_c < 10.0:
        return "watch", f"Internal temp {temp_c:.1f}°C — cluster cool"

    return "ok", "Normal"


ALERT_LEVEL = {"ok": 0, "watch": 1, "alert": 2, "emergency": 3}


def publish(pool, aht, mpr_data):
    client = MQTT.MQTT(
        broker="io.adafruit.com",
        port=8883,
        username=AIO_USER,
        password=AIO_KEY,
        socket_pool=pool,
        ssl_context=ssl.create_default_context(),
    )
    client.connect()
    base = f"{AIO_USER}/feeds/{HIVE_ID}"

    # Always publish environmental (both °C and °F)
    temp_c = aht.temperature
    temp_f = temp_c * 9 / 5 + 32
    rh     = aht.relative_humidity
    dew_c  = dew_point_c(temp_c, rh)
    dew_f  = dew_c * 9 / 5 + 32
    spread_c = temp_c - dew_c
    spread_f = spread_c * 9 / 5  # spread is a delta, so no +32

    level, reason = classify_alert(temp_c, rh, dew_c)

    client.publish(f"{base}.temp-c",        round(temp_c, 2))
    client.publish(f"{base}.temp-f",        round(temp_f, 2))
    client.publish(f"{base}.humidity",      round(rh, 1))
    client.publish(f"{base}.dew-point-c",   round(dew_c, 2))
    client.publish(f"{base}.dew-point-f",   round(dew_f, 2))
    client.publish(f"{base}.dew-spread-c",  round(spread_c, 2))
    client.publish(f"{base}.dew-spread-f",  round(spread_f, 2))
    client.publish(f"{base}.alert-level",   ALERT_LEVEL[level])
    client.publish(f"{base}.alert-reason",  f"{level.upper()}: {reason}")

    # MPR121 data only if Phase 2 pads are wired
    if mpr_data is not None:
        pads, cluster_delta, spike_counts, spike_peak = mpr_data
        for pad, d, c, p in zip(pads, cluster_delta, spike_counts, spike_peak):
            client.publish(f"{base}.cluster-pad-{pad}", round(d, 1))
            client.publish(f"{base}.spikes-pad-{pad}", c)
            client.publish(f"{base}.peak-pad-{pad}",   p)

    client.disconnect()


def go_to_sleep(seconds):
    wake = alarm.time.TimeAlarm(monotonic_time=time.monotonic() + seconds)
    alarm.exit_and_deep_sleep_until_alarms(wake)


# ── Main ────────────────────────────────────────────────────────────────────
def main():
    print("=" * 60)
    print(f"Wake @ {time.monotonic():.1f}s — Richford hive monitor")

    i2c = board.STEMMA_I2C()

    # AHT20 is required
    aht = adafruit_ahtx0.AHTx0(i2c)
    time.sleep(0.5)

    # MPR121 is optional
    mpr = probe_mpr121(i2c) if MPR121_ACTIVE_PADS else None
    mpr_data = None

    if mpr and MPR121_ACTIVE_PADS:
        print(f"MPR121 found, sampling pads {MPR121_ACTIVE_PADS}...")
        baseline = load_baseline(len(MPR121_ACTIVE_PADS))
        new_baseline, cluster_delta, spike_counts, spike_peak = (
            fast_sample_pads(mpr, MPR121_ACTIVE_PADS,
                             FAST_SAMPLE_S, FAST_SAMPLE_HZ, baseline)
        )
        save_baseline(new_baseline)
        mpr_data = (MPR121_ACTIVE_PADS, cluster_delta, spike_counts, spike_peak)
        for pad, d, c, p in zip(MPR121_ACTIVE_PADS, cluster_delta,
                                 spike_counts, spike_peak):
            print(f"  pad {pad}: Δ={d:+6.1f}  spikes={c}  peak={p}")
    else:
        print("MPR121 not active this cycle (Phase 2 pending).")

    t_c = aht.temperature
    t_f = t_c * 9 / 5 + 32
    rh  = aht.relative_humidity
    d_c = dew_point_c(t_c, rh)
    spread = t_c - d_c
    level, reason = classify_alert(t_c, rh, d_c)
    print(f"Temp: {t_c:.2f}°C ({t_f:.2f}°F)   Humidity: {rh:.1f}%RH")
    print(f"Dew point: {d_c:.2f}°C   Spread: {spread:.2f}°C")
    print(f"Alert: [{level.upper()}] {reason}")

    try:
        pool = connect_wifi()
        publish(pool, aht, mpr_data)
        print("Published.")
    except Exception as e:
        print("Publish failed:", e)

    print(f"Sleeping {WAKE_INTERVAL_S}s...")
    go_to_sleep(WAKE_INTERVAL_S)


main()
