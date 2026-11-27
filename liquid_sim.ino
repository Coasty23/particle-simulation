#include <SPI.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <MPU9250_WE.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

// Hardware SPI uses D11 (MOSI) and D13 (SCK) automatically on Uno R4
#define OLED_DC     8
#define OLED_RESET  6
#define OLED_CS     10

#define BUTTON_PIN   2     // Digital pin 2 wired to GND
#define MPU9250_ADDR 0x68  // 0x68 default (0x69 if AD0 is pulled HIGH)

U8G2_SSD1306_128X64_NONAME_F_4W_HW_SPI u8g2(U8G2_R0, /*cs=*/OLED_CS, /*dc=*/OLED_DC, /*reset=*/OLED_RESET);
MPU9250_WE myMPU9250 = MPU9250_WE(MPU9250_ADDR);

// ---- PHYSICS BEGIN ---------------------------------------------------------
// Liquid = particles with "double density relaxation" (Clavet et al. 2005):
// each particle feels pressure from neighbours (stay spread out, don't
// compress) plus near-pressure (don't clump) plus viscosity (flow together).
// Units are screen pixels and one simulation step per frame.

const int   MAX_PARTICLES = 120;
const int   SPAWN_BATCH   = 6;      // particles added per button press
const int   BOX_MARGIN    = 2;      // wall inset from screen edge (px)

const float H             = 5.0f;   // interaction radius (px)  - bigger = thicker liquid
const float REST_DENSITY  = 3.0f;   // target density           - bigger = particles pack tighter
const float STIFFNESS     = 0.10f;  // pressure strength
const float STIFFNESS_NEAR= 2.00f;  // anti-clumping strength
const float VISC_SIGMA    = 0.04f;  // viscosity (linear)       - bigger = honey, smaller = water
const float VISC_BETA     = 0.02f;  // viscosity (quadratic)
const float GRAVITY_SCALE = 0.10f;  // px/frame^2 per g of tilt
const float WALL_DAMPING  = 0.3f;   // velocity kept when hitting a wall (0..1)
const float MAX_SPEED     = 3.0f;   // px/frame clamp for stability

struct Particle {
  float x, y;      // position
  float px, py;    // previous position
  float vx, vy;    // velocity
};

Particle p[MAX_PARTICLES];
int count = 0;

float wallL() { return BOX_MARGIN + 1; }
float wallR() { return SCREEN_WIDTH - BOX_MARGIN - 2; }
float wallT() { return BOX_MARGIN + 1; }
float wallB() { return SCREEN_HEIGHT - BOX_MARGIN - 2; }

void addParticles(int n, float gx, float gy) {
  // Spawn in a small blob at the "top" (the side opposite gravity)
  float cx = SCREEN_WIDTH / 2.0f - gx * 40.0f;
  float cy = SCREEN_HEIGHT / 2.0f - gy * 20.0f;
  for (int k = 0; k < n && count < MAX_PARTICLES; k++) {
    Particle &q = p[count++];
    q.x = constrain(cx + random(-30, 31) / 10.0f, wallL(), wallR());
    q.y = constrain(cy + random(-30, 31) / 10.0f, wallT(), wallB());
    q.px = q.x; q.py = q.y;
    q.vx = 0; q.vy = 0;
  }
}

void stepLiquid(float gx, float gy) {
  // gx, gy: gravity direction in screen space, in g (about -1..1)
  const float ax = gx * GRAVITY_SCALE;
  const float ay = gy * GRAVITY_SCALE;
  const float H2 = H * H;

  // 1. gravity
  for (int i = 0; i < count; i++) {
    p[i].vx += ax;
    p[i].vy += ay;
  }

  // 2. viscosity (each pair once)
  for (int i = 0; i < count; i++) {
    for (int j = i + 1; j < count; j++) {
      float dx = p[j].x - p[i].x;
      float dy = p[j].y - p[i].y;
      float d2 = dx * dx + dy * dy;
      if (d2 < H2 && d2 > 1e-6f) {
        float d = sqrtf(d2);
        float q = d / H;
        float nx = dx / d, ny = dy / d;
        float u = (p[i].vx - p[j].vx) * nx + (p[i].vy - p[j].vy) * ny;  // approach speed
        if (u > 0) {
          float I = (1.0f - q) * (VISC_SIGMA * u + VISC_BETA * u * u);
          p[i].vx -= 0.5f * I * nx; p[i].vy -= 0.5f * I * ny;
          p[j].vx += 0.5f * I * nx; p[j].vy += 0.5f * I * ny;
        }
      }
    }
  }

  // 3. move
  for (int i = 0; i < count; i++) {
    p[i].px = p[i].x;
    p[i].py = p[i].y;
    p[i].x += p[i].vx;
    p[i].y += p[i].vy;
  }

  // 4. double density relaxation (pressure)
  for (int i = 0; i < count; i++) {
    float rho = 0, rhoNear = 0;
    for (int j = 0; j < count; j++) {
      if (j == i) continue;
      float dx = p[j].x - p[i].x;
      float dy = p[j].y - p[i].y;
      float d2 = dx * dx + dy * dy;
      if (d2 < H2) {
        float q = 1.0f - sqrtf(d2) / H;
        rho     += q * q;
        rhoNear += q * q * q;
      }
    }
    float P     = STIFFNESS * (rho - REST_DENSITY);
    float PNear = STIFFNESS_NEAR * rhoNear;
    float sx = 0, sy = 0;
    for (int j = 0; j < count; j++) {
      if (j == i) continue;
      float dx = p[j].x - p[i].x;
      float dy = p[j].y - p[i].y;
      float d2 = dx * dx + dy * dy;
      if (d2 < H2 && d2 > 1e-6f) {
        float d = sqrtf(d2);
        float q = 1.0f - d / H;
        float D = P * q + PNear * q * q;
        float nx = dx / d, ny = dy / d;
        p[j].x += 0.5f * D * nx; p[j].y += 0.5f * D * ny;
        sx -= 0.5f * D * nx;     sy -= 0.5f * D * ny;
      }
    }
    p[i].x += sx;
    p[i].y += sy;
  }

  // 5. walls, then velocity from actual displacement
  for (int i = 0; i < count; i++) {
    if (p[i].x < wallL()) { p[i].x = wallL(); p[i].px = p[i].x + (p[i].x - p[i].px) * WALL_DAMPING; }
    if (p[i].x > wallR()) { p[i].x = wallR(); p[i].px = p[i].x + (p[i].x - p[i].px) * WALL_DAMPING; }
    if (p[i].y < wallT()) { p[i].y = wallT(); p[i].py = p[i].y + (p[i].y - p[i].py) * WALL_DAMPING; }
    if (p[i].y > wallB()) { p[i].y = wallB(); p[i].py = p[i].y + (p[i].y - p[i].py) * WALL_DAMPING; }

    p[i].vx = p[i].x - p[i].px;
    p[i].vy = p[i].y - p[i].py;
    float s2 = p[i].vx * p[i].vx + p[i].vy * p[i].vy;
    if (s2 > MAX_SPEED * MAX_SPEED) {
      float s = MAX_SPEED / sqrtf(s2);
      p[i].vx *= s; p[i].vy *= s;
    }
  }
}
// ---- PHYSICS END -----------------------------------------------------------

float gxFilt = 0.0f, gyFilt = 1.0f;   // smoothed gravity direction (start: down)

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  delay(100);

  Wire.begin();
  Wire.setClock(400000);

  u8g2.begin();
  u8g2.clearBuffer();
  u8g2.sendBuffer();

  if (!myMPU9250.init()) {
    Serial.println("MPU9250 init() returned false - check wiring/address if tilt does not respond");
  }

  // Keep the board flat and still at power-up so the offsets are measured.
  myMPU9250.autoOffsets();
  myMPU9250.setAccRange(MPU9250_ACC_RANGE_4G);
  myMPU9250.enableAccDLPF(true);
  myMPU9250.setAccDLPF(MPU9250_DLPF_6);

  randomSeed(analogRead(A0));
  addParticles(40, 0, 1);
}

void loop() {
  static bool lastButtonState = HIGH;
  static unsigned long lastPress = 0;
  bool currentButtonState = digitalRead(BUTTON_PIN);

  if (lastButtonState == HIGH && currentButtonState == LOW && millis() - lastPress > 200) {
    addParticles(SPAWN_BATCH, gxFilt, gyFilt);
    lastPress = millis();
  }
  lastButtonState = currentButtonState;

  xyzFloat g = myMPU9250.getGValues();

  // Same axis mapping as before (sensor mounted perpendicular to the screen).
  // If the liquid pools toward the wrong side, flip the sign(s) here.
  float gx = -g.y;
  float gy = -g.x;

  // Low-pass filter so the liquid doesn't jitter with sensor noise
  gxFilt += 0.2f * (gx - gxFilt);
  gyFilt += 0.2f * (gy - gyFilt);

  stepLiquid(gxFilt, gyFilt);

  u8g2.clearBuffer();
  u8g2.drawFrame(BOX_MARGIN - 1, BOX_MARGIN - 1, SCREEN_WIDTH - 2 * (BOX_MARGIN - 1), SCREEN_HEIGHT - 2 * (BOX_MARGIN - 1));
  for (int i = 0; i < count; i++) {
    u8g2.drawDisc((int)(p[i].x + 0.5f), (int)(p[i].y + 0.5f), 1);
  }
  u8g2.sendBuffer();
}
