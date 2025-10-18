#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

/*================= エンコーダ設定 =================*/
#define ENC_A_PIN 34
#define PULSES_PER_REV 5
#define SAMPLE_INTERVAL_MS 10
#define STOP_TIMEOUT_MS 500

/*================= MOSFET(PWM)設定 =================*/
#define MOTOR_PWM_PIN 25
const int PWM_CHANNEL = 0;
const int PWM_FREQ_HZ = 20000; // 必要なら 10000 に
const int PWM_RES_BITS = 10;
const int PWM_MAX = (1 << PWM_RES_BITS) - 1;

/*================= アナログ入力(電圧→current計算) =================*/
#define ANALOG_PIN 35 // ADC1_CH7 (入力専用)
volatile uint32_t pulseCount = 0;
volatile uint32_t lastPulseTime = 0;

uint32_t lastSampleTime = 0;
float rpm = 0.0f;
float omega = 0.0f;

// ---- current の500ms移動平均（SMA）----
const int CURRENT_MA_MS = 500;
const int CURRENT_MA_LEN = (CURRENT_MA_MS + SAMPLE_INTERVAL_MS - 1) / SAMPLE_INTERVAL_MS; // 天井(ceil)
float curBuf[CURRENT_MA_LEN] = {0};
int curIdx = 0;
int curCount = 0;
float curSum = 0.0f;

// 2000〜10000rpm（1000刻み）から選択
float target_rpm = 2000.0f;

/*================= “現在有効”な制御パラメータ（スケジュールから適用） =================*/
float Kp = 0.9f, Ki = 0.55f, Kd = 0.05f;
float PWM_PER_RPM = 0.60f;
float FF_A = 0.50f, FF_B = 50.0f, FF_GAIN = 0.7f;
float INTEGRAL_ENABLE_ERR = 120.0f;
float DEADZONE_RPM = 20.0f, PROP_NEAR = 0.4f;
int PWM_SLEW = 80, PWM_MIN_RUN = 180, PWM_KICK = 420;
int pwm_out_prev = 0;

/*================= 速度推定（period+EMA） =================*/
volatile uint32_t lastEdgeUs = 0;
volatile uint32_t instPeriodUs = 0;
float periodEmaUs = 0.0f, PERIOD_EMA_ALPHA = 0.18f;
float rpm_filt_prev = 0.0f, deriv_lp = 0.0f, DERV_ALPHA = 0.2f;

/*================= 内部状態 =================*/
float integral = 0.0f, prev_error = 0.0f;
const float INTEGRAL_MIN = -2000.0f, INTEGRAL_MAX = 2000.0f;

/*================= ESP-NOW 送信設定 =================*/
uint8_t PEER_MAC[6] = {0x14, 0x2B, 0x2F, 0xEE, 0xA8, 0x0C};

// ★current を追加した構造体（受信側も同じ定義にしてください）
typedef struct __attribute__((packed))
{
  float target_rpm;
  float rpm;
  float err;
  int32_t pwm;
  float current; // 追加
  uint32_t ms;
} Telemetry;

void onEspNowSent(const uint8_t *mac, esp_now_send_status_t status) {}

void IRAM_ATTR encoderISR()
{
  uint32_t now = micros();
  if (lastEdgeUs != 0)
    instPeriodUs = now - lastEdgeUs;
  lastEdgeUs = now;
  pulseCount++;
  lastPulseTime = now;
}

void setMotorPWM(int pwm_cmd)
{
  if (pwm_cmd < 0)
    pwm_cmd = 0;
  if (pwm_cmd > PWM_MAX)
    pwm_cmd = PWM_MAX;
  int delta = pwm_cmd - pwm_out_prev;
  if (delta > PWM_SLEW)
    pwm_cmd = pwm_out_prev + PWM_SLEW;
  if (delta < -PWM_SLEW)
    pwm_cmd = pwm_out_prev - PWM_SLEW;
  ledcWrite(PWM_CHANNEL, pwm_cmd);
  pwm_out_prev = pwm_cmd;
}

/*================= ゲインスケジュール =================*/
struct Gains
{
  float Kp, Ki, Kd;
  float PWM_PER_RPM;
  float FF_A, FF_B, FF_GAIN;
  float INTEGRAL_ENABLE_ERR;
  float DEADZONE_RPM, PROP_NEAR;
  int PWM_SLEW;
  int PWM_MIN_RUN, PWM_KICK;
};

Gains GAINS_TABLE[9] = {
    /*2000*/ {0.90f, 0.50f, 0.02f, 0.55f, 0.35f, 30.0f, 0.5f, 90.0f, 30.0f, 0.4f, 60, 160, 360},
    /*3000*/ {1.05f, 0.58f, 0.03f, 0.68f, 0.47f, 45.0f, 0.7f, 110.0f, 25.0f, 0.5f, 75, 180, 420},
    /*4000*/ {1.00f, 0.56f, 0.04f, 0.66f, 0.50f, 50.0f, 0.7f, 120.0f, 20.0f, 0.4f, 80, 180, 420},
    /*5000*/ {0.95f, 0.55f, 0.05f, 0.64f, 0.50f, 50.0f, 0.7f, 120.0f, 20.0f, 0.4f, 80, 180, 430},
    /*6000*/ {0.92f, 0.52f, 0.06f, 0.62f, 0.52f, 55.0f, 0.7f, 130.0f, 20.0f, 0.4f, 85, 185, 440},
    /*7000*/ {0.90f, 0.50f, 0.07f, 0.60f, 0.55f, 60.0f, 0.7f, 130.0f, 20.0f, 0.4f, 90, 190, 450},
    /*8000*/ {0.85f, 0.48f, 0.08f, 0.58f, 0.56f, 60.0f, 0.65f, 140.0f, 20.0f, 0.35f, 95, 200, 460},
    /*9000*/ {0.82f, 0.46f, 0.09f, 0.56f, 0.58f, 65.0f, 0.65f, 140.0f, 20.0f, 0.35f, 100, 210, 470},
    /*10000*/ {0.80f, 0.44f, 0.10f, 0.55f, 0.60f, 70.0f, 0.65f, 150.0f, 20.0f, 0.30f, 110, 220, 480},
};

int targetToIndex(float tgt)
{
  int idx = (int)((tgt - 2000.0f) / 1000.0f + 0.5f);
  if (idx < 0)
    idx = 0;
  if (idx > 8)
    idx = 8;
  return idx;
}

void applyGainsForTarget(float tgt)
{
  Gains g = GAINS_TABLE[targetToIndex(tgt)];
  Kp = g.Kp;
  Ki = g.Ki;
  Kd = g.Kd;
  PWM_PER_RPM = g.PWM_PER_RPM;
  FF_A = g.FF_A;
  FF_B = g.FF_B;
  FF_GAIN = g.FF_GAIN;
  INTEGRAL_ENABLE_ERR = g.INTEGRAL_ENABLE_ERR;
  DEADZONE_RPM = g.DEADZONE_RPM;
  PROP_NEAR = g.PROP_NEAR;
  PWM_SLEW = g.PWM_SLEW;
  PWM_MIN_RUN = g.PWM_MIN_RUN;
  PWM_KICK = g.PWM_KICK;

  integral = 0.0f;
  prev_error = 0.0f;
  deriv_lp = 0.0f;

  Serial.print("[GAINS] idx=");
  Serial.print(targetToIndex(tgt));
  Serial.print(" Kp=");
  Serial.print(Kp, 2);
  Serial.print(" Ki=");
  Serial.print(Ki, 2);
  Serial.print(" Kd=");
  Serial.print(Kd, 2);
  Serial.print(" P/R=");
  Serial.print(PWM_PER_RPM, 2);
  Serial.print(" FF=(");
  Serial.print(FF_A, 2);
  Serial.print(",");
  Serial.print(FF_B, 1);
  Serial.print(")x");
  Serial.print(FF_GAIN, 2);
  Serial.print(" SLEW=");
  Serial.print(PWM_SLEW);
  Serial.print(" MIN=");
  Serial.print(PWM_MIN_RUN);
  Serial.print(" KICK=");
  Serial.println(PWM_KICK);
}

bool initEspNow()
{
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK)
    return false;
  esp_now_register_send_cb(onEspNowSent);
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, PEER_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK)
    return false;
  return true;
}

/*================= 初期化 =================*/
void setup()
{
  Serial.begin(115200);
  delay(300);

  // エンコーダ
  pinMode(ENC_A_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN), encoderISR, RISING);

  // PWM
  ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(MOTOR_PWM_PIN, PWM_CHANNEL);
  ledcWrite(PWM_CHANNEL, 0);

  // 目標切替ボタン
  pinMode(14, INPUT_PULLUP);

  // アナログ入力設定
  pinMode(ANALOG_PIN, INPUT);
  analogReadResolution(12);                      // 0..4095
  analogSetPinAttenuation(ANALOG_PIN, ADC_11db); // ～約3.3V

  // ESP-NOW
  if (!initEspNow())
  {
    Serial.println("[ERR] ESP-NOW init failed.");
  }
  else
  {
    Serial.print("[OK] ESP-NOW Peer: ");
    for (int i = 0; i < 6; ++i)
      Serial.printf("%02X%s", PEER_MAC[i], (i < 5 ? ":" : "\n"));
  }

  applyGainsForTarget(target_rpm);

  lastSampleTime = millis();
  Serial.println("=== ESP32 + Gain-scheduled PI(D) + ESP-NOW + ADC current ===");
}

/*================= メインループ =================*/
void loop()
{
  uint32_t now_ms = millis();
  if (now_ms - lastSampleTime < SAMPLE_INTERVAL_MS)
    return;
  lastSampleTime += SAMPLE_INTERVAL_MS;

  const float dt = SAMPLE_INTERVAL_MS / 1000.0f;

  // 目標値切替（ボタン）
  static bool prevBtn = true;
  bool btn = digitalRead(14); // プルアップ：押下でLOW
  if (!btn && prevBtn)
  {
    target_rpm += 1000.0f;
    if (target_rpm > 10000.0f)
      target_rpm = 2000.0f;
    applyGainsForTarget(target_rpm);
  }
  prevBtn = btn;

  // ---- 速度推定（period法 + EMA）----
  noInterrupts();
  uint32_t pUs = instPeriodUs;
  instPeriodUs = 0;
  uint32_t lastPulseUs = lastPulseTime;
  uint32_t lastEdge = lastEdgeUs;
  interrupts();

  if (periodEmaUs <= 0.0f && pUs > 0)
    periodEmaUs = (float)pUs;
  if (pUs > 0)
    periodEmaUs = PERIOD_EMA_ALPHA * (float)pUs + (1.0f - PERIOD_EMA_ALPHA) * periodEmaUs;

  if (lastEdge == 0 || (micros() - lastPulseUs) > (uint32_t)STOP_TIMEOUT_MS * 1000UL)
  {
    rpm = 0.0f;
    omega = 0.0f;
  }
  else if (periodEmaUs > 0.0f)
  {
    float rev_per_sec = 1.0e6f / periodEmaUs;
    float rps = rev_per_sec / (float)PULSES_PER_REV;
    rpm = rps * 60.0f;
    omega = rps * 2.0f * PI;
  }

  // 測定値微分（D項用）
  float drpm = (rpm - rpm_filt_prev) / dt;
  rpm_filt_prev = rpm;
  deriv_lp = DERV_ALPHA * drpm + (1.0f - DERV_ALPHA) * deriv_lp;

  // ---- PI(D) 制御（片方向PWM）----
  if (target_rpm < 0.0f)
    target_rpm = 0.0f;
  float error = target_rpm - rpm;

  float Kp_eff = (fabs(error) < DEADZONE_RPM) ? (Kp * PROP_NEAR) : Kp;

  if (fabs(error) < INTEGRAL_ENABLE_ERR)
  {
    integral += error * dt;
    const float LAMBDA = 0.02f;
    integral *= (1.0f - LAMBDA * dt);
    if (integral > INTEGRAL_MAX)
      integral = INTEGRAL_MAX;
    if (integral < INTEGRAL_MIN)
      integral = INTEGRAL_MIN;
  }

  float u_p = Kp_eff * error;
  float u_i = Ki * integral;
  float u_d = -Kd * deriv_lp; // 測定値微分→符号は“−”
  float u_rpm = u_p + u_i + u_d;

  int pwm_pi = (int)(u_rpm * PWM_PER_RPM);

  int pwm_ff = (int)(FF_A * target_rpm + FF_B);
  if (pwm_ff < 0)
    pwm_ff = 0;
  int pwm_cmd = pwm_ff + (int)(FF_GAIN * pwm_pi);

  if (rpm < 5.0f && target_rpm > 0.0f)
  {
    if (pwm_cmd < PWM_KICK)
      pwm_cmd = PWM_KICK;
  }
  if (pwm_cmd > 0 && pwm_cmd < PWM_MIN_RUN)
    pwm_cmd = PWM_MIN_RUN;

  if (pwm_cmd < 0)
    pwm_cmd = 0;
  if (pwm_cmd > PWM_MAX)
    pwm_cmd = PWM_MAX;
  setMotorPWM(pwm_cmd);

  /* ---- アナログ→current 計算（500ms移動平均） ---- */
  uint16_t adc_raw = analogRead(ANALOG_PIN);        // 0..4095
  float current_inst = (170.0f + adc_raw) / 370.0f; // 元の式そのまま（瞬時値）

  // 移動平均更新
  curSum -= curBuf[curIdx];
  curBuf[curIdx] = current_inst;
  curSum += current_inst;
  curIdx = (curIdx + 1) % CURRENT_MA_LEN;
  if (curCount < CURRENT_MA_LEN)
    curCount++;

  // これを以後の“current”として使用（シリアル/ESP-NOWとも）
  float current = curSum / curCount;

  /* ---- シリアル ---- */
  Serial.print("tgt: ");
  Serial.print(target_rpm, 0);
  Serial.print("  rpm: ");
  Serial.print(rpm, 1);
  Serial.print("  err: ");
  Serial.print(error, 1);
  Serial.print("  pwm: ");
  Serial.print(pwm_cmd);
  Serial.print("  current: ");
  Serial.println(current, 3);

  /* ---- ESP-NOW 送信（current を追加） ---- */
  Telemetry pkt;
  pkt.target_rpm = target_rpm;
  pkt.rpm = rpm;
  pkt.err = error;
  pkt.pwm = pwm_cmd;
  pkt.current = current; // 追加
  pkt.ms = now_ms;

  esp_now_send(PEER_MAC, (const uint8_t *)&pkt, sizeof(pkt));
}
