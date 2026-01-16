#!/usr/bin/env python3
# Dual VL53L0X on Raspberry Pi 4B (I2C + XSHUT) with Firebase

import time
import RPi.GPIO as GPIO
from smbus2 import SMBus
import firebase_admin
from firebase_admin import credentials, firestore
import threading

# ---------- CONFIG ----------
I2C_BUS_ID   = 1
ADDR_DEFAULT = 0x29
ADDR_ALT     = 0x31
XSHUT_TOP    = 17
XSHUT_BOTTOM = 22

OFFSET_TOP_MM    = 20
OFFSET_BOTTOM_MM = 20
RAW_MIN_MM       = 20

REINIT_BACKOFF_S = 0.05

# Rate control / smoothing
READ_PERIOD_S  = 0.02   # sensor read period (~50 Hz)
PRINT_PERIOD_S = 0.33   # print period  (≈3 Hz) -> increase to slow down more
EMA_ALPHA      = 0.35   # 0..1, lower = stronger smoothing; set to 1.0 to disable EMA

# Error monitoring
ERROR_THRESHOLD_MM = 40  # إذا تجاوزت القراءة هذا الحد
ERROR_TIMEOUT_S = 30     # لمدة هذه الثواني

# Firebase configuration
FIREBASE_CREDENTIALS_PATH ="/home/pi/smart_chair/firebase_credentials.json"
FIRESTORE_COLLECTION = "Notifications"
CHAIR_COLLECTION = "chairs"
CHAIR_DOCUMENT = "chair_01"

# ---------- Firebase Initialization ----------
def init_firebase():
    try:
        # إذا لم يتم تهيئة Firebase بعد
        if not firebase_admin._apps:
            cred = credentials.Certificate(FIREBASE_CREDENTIALS_PATH)
            firebase_admin.initialize_app(cred)

        db = firestore.client()
        return db
    except Exception as e:
        print(f"Firebase initialization failed: {e}")
        return None

# ---------- Get Current Active User ----------
def get_current_user_id(db):
    """جلب userId من chairs/chair_01"""
    try:
        chair_ref = db.collection(CHAIR_COLLECTION).document(CHAIR_DOCUMENT)
        chair_doc = chair_ref.get()
        
        if chair_doc.exists:
            data = chair_doc.to_dict()
            user_id = data.get('currentUserId')
            if user_id:
                return user_id
            else:
                print("⚠️  currentUserId not found in chair_01 document")
                return None
        else:
            print("⚠️  chair_01 document does not exist")
            return None
            
    except Exception as e:
        print(f"❌ Error getting current user ID: {e}")
        return None

# ---------- Firebase Error Logger ----------
def log_error_to_firestore(db, sensor_type, duration, value):
    """تسجيل الخطأ في Firestore"""
    def send_to_firestore():
        try:
            # جلب userId الحالي
            user_id = get_current_user_id(db)
            
            if not user_id:
                print("⚠️  No active user found - notification not sent")
                return
            
            # reason per sensor (Top/Bottom)
            reasons = {
                "Top": "Your upper back is not straight. Lean back and sit upright.",
                "Bottom": "Your lower back is not touching the chair. Sit back and align your posture."
            }
            reason_msg = reasons.get(sensor_type, "Posture issue detected. Please correct your position.")

            error_data = {
                "reason": reason_msg,
                "read": False,
                "userId": user_id,  # إضافة userId هنا
                "Timestamp": firestore.SERVER_TIMESTAMP
            }

            doc_ref = db.collection(FIRESTORE_COLLECTION).document()
            doc_ref.set(error_data)

            print(f"✅ Error logged to Firebase: {sensor_type} - {value}mm for {duration}s (User: {user_id})")

        except Exception as e:
            print(f"❌ Failed to log error to Firebase: {e}")

    # تشغيل في thread منفصل لتجنب تأخير القراءات
    thread = threading.Thread(target=send_to_firestore)
    thread.daemon = True
    thread.start()

# ---------- I2C helper ----------
class I2C:
    def __init__(self, bus_id=1):
        self.bus = SMBus(bus_id)
    def rd(self, addr, reg, n=1):
        return self.bus.read_i2c_block_data(addr, reg, n)
    def wr(self, addr, reg, data):
        if isinstance(data, int):
            data = [data]
        self.bus.write_i2c_block_data(addr, reg, list(data))
    def present(self, addr):
        try:
            self.bus.read_byte(addr)
            return True
        except OSError:
            return False

# ---------- Minimal VL53L0X driver ----------
REG_SYSRANGE_START                      = 0x00
REG_SYSTEM_SEQUENCE_CONFIG              = 0x01
REG_SYSTEM_INTERRUPT_CLEAR              = 0x0B
REG_GPIO_HV_MUX_ACTIVE_HIGH             = 0x84
REG_SYSTEM_INTERRUPT_CONFIG_GPIO        = 0x0A
REG_I2C_SLAVE_DEVICE_ADDRESS            = 0x8A
REG_RESULT_INTERRUPT_STATUS             = 0x13
REG_RESULT_RANGE_STATUS                 = 0x14
REG_MSRC_CONFIG_CONTROL                 = 0x60
REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE   = 0x44
REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD     = 0x70
REG_PRE_RANGE_CONFIG_VCSEL_PERIOD       = 0x50
REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI  = 0x51
REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI= 0x71

def _timeout_microseconds_to_mclks(us, period_pclks):
    return max(1, int((us * 1000 + (period_pclks*1655)//2) // (period_pclks*1655)))

def _vcsel_period_pclks(vcsel_period_reg):
    return max(2, (vcsel_period_reg + 1) << 1)

class VL53L0X:
    def __init__(self, i2c: I2C, address=0x29, timing_budget_us=40000, pre_vcsel=12, final_vcsel=8):
        self.i2c = i2c
        self.address = address
        self.i2c.wr(self.address, REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04)
        tmp = self.i2c.rd(self.address, REG_GPIO_HV_MUX_ACTIVE_HIGH, 1)[0]
        self.i2c.wr(self.address, REG_GPIO_HV_MUX_ACTIVE_HIGH, tmp & ~0x10)
        self.i2c.wr(self.address, REG_SYSTEM_INTERRUPT_CLEAR, 0x01)
        self.i2c.wr(self.address, REG_SYSTEM_SEQUENCE_CONFIG, 0xFF)
        self.i2c.wr(self.address, REG_MSRC_CONFIG_CONTROL, 0x12)
        self.i2c.wr(self.address, REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE, [0x00, 0x10])
        self.set_vcsel_pulse_period(pre_range=pre_vcsel, final_range=final_vcsel)
        self.set_measurement_timing_budget(timing_budget_us)
        time.sleep(0.01)

    def set_address(self, new_addr):
        self.i2c.wr(self.address, REG_I2C_SLAVE_DEVICE_ADDRESS, new_addr & 0x7F)
        time.sleep(0.005)
        self.address = new_addr & 0x7F

    def set_vcsel_pulse_period(self, pre_range=12, final_range=8):
        pre_reg = max(0, (pre_range >> 1) - 1)
        fin_reg = max(0, (final_range >> 1) - 1)
        self.i2c.wr(self.address, REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, pre_reg & 0xFF)
        self.i2c.wr(self.address, REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, fin_reg & 0xFF)

    def set_measurement_timing_budget(self, budget_us):
        pre_us = int(budget_us * 0.35)
        fin_us = int(budget_us * 0.40)
        pre_mclks = _timeout_microseconds_to_mclks(pre_us, _vcsel_period_pclks(self.i2c.rd(self.address, REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, 1)[0]))
        fin_mclks = _timeout_microseconds_to_mclks(fin_us, _vcsel_period_pclks(self.i2c.rd(self.address, REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, 1)[0]))
        self.i2c.wr(self.address, REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, [(pre_mclks >> 8) & 0xFF, pre_mclks & 0xFF])
        self.i2c.wr(self.address, REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, [(fin_mclks >> 8) & 0xFF, fin_mclks & 0xFF])

    def _wait_data_ready(self, timeout_ms=2000):
        t0 = time.time()
        while True:
            try:
                s = self.i2c.rd(self.address, REG_RESULT_INTERRUPT_STATUS, 1)[0]
            except OSError:
                return False
            if (s & 0x07) != 0:
                return True
            if (time.time() - t0) * 1000 > timeout_ms:
                return False
            time.sleep(0.002)

    def read_mm(self, timeout_ms=2000):
        self.i2c.wr(self.address, REG_SYSRANGE_START, 0x01)
        if not self._wait_data_ready(timeout_ms):
            return None
        hi, lo = self.i2c.rd(self.address, REG_RESULT_RANGE_STATUS + 10, 2)
        dist = (hi << 8) | lo
        self.i2c.wr(self.address, REG_SYSTEM_INTERRUPT_CLEAR, 0x01)
        return dist

# ---------- GPIO helpers ----------
def gpio_setup():
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(XSHUT_TOP, GPIO.OUT, initial=GPIO.LOW)
    GPIO.setup(XSHUT_BOTTOM, GPIO.OUT, initial=GPIO.LOW)

def bring_up(pin, delay_s=0.02):
    GPIO.output(pin, GPIO.HIGH)
    time.sleep(delay_s)

# ---------- Normalization ----------
def normalize_mm(raw_mm, offset_mm):
    if raw_mm is None:
        return None
    val = raw_mm - RAW_MIN_MM - offset_mm
    return 0 if val < 0 else val

# ---------- Safe (re)initialization ----------
def reinit_sensors(i2c):
    GPIO.output(XSHUT_TOP, GPIO.LOW)
    GPIO.output(XSHUT_BOTTOM, GPIO.LOW)
    time.sleep(REINIT_BACKOFF_S)

    bring_up(XSHUT_BOTTOM, 0.03)
    if not i2c.present(ADDR_DEFAULT):
        raise RuntimeError("Bottom sensor not detected at default address during reinit")
    bottom = VL53L0X(i2c, ADDR_DEFAULT)
    bottom.set_address(ADDR_ALT)
    time.sleep(0.01)

    bring_up(XSHUT_TOP, 0.03)
    if not i2c.present(ADDR_DEFAULT):
        raise RuntimeError("Top sensor not detected at default address during reinit")
    top = VL53L0X(i2c, ADDR_DEFAULT)

    if not i2c.present(ADDR_ALT) or not i2c.present(ADDR_DEFAULT):
        raise RuntimeError("Addressing verification failed after reinit")

    return top, bottom

# ---------- EMA helper ----------
def ema(prev, val, alpha):
    if prev is None:
        return val
    # alpha here is smoothing factor where smaller = more smoothing
    return (1.0 - alpha) * prev + alpha * val

# ---------- Error monitoring ----------
class SensorMonitor:
    def __init__(self, threshold_mm, timeout_s, sensor_name, db):
        self.threshold = threshold_mm
        self.timeout = timeout_s
        self.sensor_name = sensor_name
        self.db = db
        self.exceed_start_time = None
        self.error_triggered = False
        self.error_logged = False
        self.last_sent_time = None  # NEW: to resend every timeout while still exceeding

    def update(self, value):
        if value is None:
            return False

        now = time.time()

        if value > self.threshold:
            if self.exceed_start_time is None:
                self.exceed_start_time = now
                self.last_sent_time = None

            # once exceeded for timeout, send and then resend every timeout while still exceeding
            if now - self.exceed_start_time >= self.timeout:
                if self.last_sent_time is None or (now - self.last_sent_time >= self.timeout):
                    print(f"🚨 ERROR: {self.sensor_name} sensor exceeded {self.threshold}mm for {self.timeout} seconds! (Value: {int(value)}mm)")

                    if self.db:
                        log_error_to_firestore(self.db, self.sensor_name, self.timeout, int(value))

                    self.last_sent_time = now
                    return True

        else:
            # إعادة التعيين إذا عادت القيمة إلى الطبيعي
            if self.exceed_start_time is not None:
                print(f"✅ {self.sensor_name} sensor returned to normal")

            self.exceed_start_time = None
            self.error_triggered = False
            self.error_logged = False
            self.last_sent_time = None

        return False

# ---------- Main ----------
def main():
    gpio_setup()
    i2c = I2C(bus_id=I2C_BUS_ID)

    # تهيئة Firebase
    db = init_firebase()
    if db:
        print("✅ Firebase initialized successfully")
    else:
        print("⚠️  Firebase not available - errors will be console only")

    try:
        top, bottom = reinit_sensors(i2c)
    except Exception as e:
        print(f"Init error: {e}")
        GPIO.cleanup()
        return

    print("Running... Press Ctrl+C to stop.")

    # Initialize error monitors for both sensors
    top_monitor = SensorMonitor(ERROR_THRESHOLD_MM, ERROR_TIMEOUT_S, "Top", db)
    bottom_monitor = SensorMonitor(ERROR_THRESHOLD_MM, ERROR_TIMEOUT_S, "Bottom", db)

    t_smooth = None
    b_smooth = None
    d_smooth = None

    next_print = 0.0
    last_read = 0.0

    iteration = 0
    try:
        while True:
            now = time.time()

            # Timed sensor reads
            if now - last_read >= READ_PERIOD_S:
                last_read = now
                try:
                    if (iteration % int(max(1, round(1.0 / max(READ_PERIOD_S, 1e-3))))) == 0:
                        if not i2c.present(ADDR_DEFAULT) or not i2c.present(ADDR_ALT):
                            raise RuntimeError("Address presence check failed")

                    t_raw = top.read_mm(timeout_ms=2000)
                    b_raw = bottom.read_mm(timeout_ms=2000)
                    if t_raw is None or b_raw is None:
                        raise RuntimeError("Read timeout")

                    t = normalize_mm(t_raw, OFFSET_TOP_MM)
                    b = normalize_mm(b_raw, OFFSET_BOTTOM_MM)
                    d = t - b

                    # EMA smoothing
                    if EMA_ALPHA < 1.0:
                        t_smooth = ema(t_smooth, t, EMA_ALPHA)
                        b_smooth = ema(b_smooth, b, EMA_ALPHA)
                        d_smooth = ema(d_smooth, d, EMA_ALPHA)
                    else:
                        t_smooth, b_smooth, d_smooth = t, b, d

                    # Check for errors
                    if top_monitor.update(t_smooth):
                        # الخطأ تم التعامل معه داخل الـ update
                        pass

                    if bottom_monitor.update(b_smooth):
                        # الخطأ تم التعامل معه داخل الـ update
                        pass

                except Exception as e:
                    print(f"[Recovering] {e}; reinitializing sensors...")
                    try:
                        top, bottom = reinit_sensors(i2c)
                        # Reset error monitors after reinit
                        top_monitor = SensorMonitor(ERROR_THRESHOLD_MM, ERROR_TIMEOUT_S, "Top", db)
                        bottom_monitor = SensorMonitor(ERROR_THRESHOLD_MM, ERROR_TIMEOUT_S, "Bottom", db)
                        print("Reinit OK.")
                    except Exception as e2:
                        print(f"Reinit failed: {e2}")
                        time.sleep(0.2)

                iteration += 1

            # Timed prints (slower than reads)
            if now >= next_print:
                next_print = now + PRINT_PERIOD_S
                if t_smooth is not None and b_smooth is not None and d_smooth is not None:
                    # إضافة مؤشرات إذا كانت القيم فوق الحد
                    top_indicator = " ⚠️" if t_smooth > ERROR_THRESHOLD_MM else ""
                    bottom_indicator = " ⚠️" if b_smooth > ERROR_THRESHOLD_MM else ""
                    print(f"Top:{int(t_smooth)}mm{top_indicator}  Bottom:{int(b_smooth)}mm{bottom_indicator}  Δ:{int(d_smooth)}mm")

            # Small sleep to avoid busy loop
            time.sleep(0.001)

    except KeyboardInterrupt:
        print("\nStopped by user")
    finally:
        GPIO.cleanup()

if __name__ == "__main__":
    main()