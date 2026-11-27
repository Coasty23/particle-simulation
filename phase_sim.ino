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
// One set of particles, three behaviours. Button cycles SOLID -> LIQUID -> GAS.
//   SOLID : every particle is held to a slot in a hex lattice by a damped
//           spring, so it keeps its shape and just vibrates. The whole block
//           slides toward whichever side you tilt.
//   LIQUID: double-density-relaxation fluid (pressure + viscosity), flows with tilt.
//   GAS   : free-flying particles, elastic wall/particle bounces, a thermostat
//           keeps them zipping around, tilt barely matters.

enum Phase { SOLID, LIQUID, GAS };
const char* const PHASE_NAMES[] = { "SOLID", "LIQUID", "GAS" };

const int   SOLID_COLS     = 10;
const int   SOLID_ROWS     = 10;
const int   NUM_PARTICLES  = SOLID_COLS * SOLID_ROWS;   // 100
const int   BOX_MARGIN     = 2;      // wall inset from screen edge (px)

// Solid
const float SOLID_SPACING  = 2.2f;   // lattice spacing (px)
const float SOLID_SPRING   = 0.12f;  // how hard particles are pulled to their slot
const float SOLID_DAMP     = 0.75f;  // velocity kept each frame (lower = stiffer)
const float SOLID_JITTER   = 0.06f;  // thermal vibration (px/frame)

// Liquid
const float H              = 5.0f;   // interaction radius (px)
const float REST_DENSITY   = 3.0f;
const float STIFFNESS      = 0.10f;
const float STIFFNESS_NEAR = 2.00f;
const float VISC_SIGMA     = 0.04f;  // bigger = honey, smaller = water
const float VISC_BETA      = 0.02f;
const float GRAVITY_SCALE  = 0.10f;  // px/frame^2 per g of tilt
const float WALL_DAMPING   = 0.3f;   // velocity kept when a liquid hits a wall
const float MAX_SPEED      = 3.0f;

// Gas
const float GAS_SPEED      = 1.6f;   // average px/frame
const float GAS_THERMOSTAT = 0.05f;  // how fast speeds are pulled back to GAS_SPEED
const float GAS_GRAVITY    = 0.01f;  // tilt barely affects a gas

struct Particle {
  float x, y;      // position
  float px, py;    // previous position (liquid)
  float vx, vy;    // velocity
};

Particle p[NUM_PARTICLES];
int slotOf[NUM_PARTICLES];   // lattice slot each particle belongs to (solid)
Phase phase = SOLID;

float wallL() { return BOX_MARGIN + 1; }
float wallR() { return SCREEN_WIDTH - BOX_MARGIN - 2; }
float wallT() { return BOX_MARGIN + 1; }
float wallB() { return SCREEN_HEIGHT - BOX_MARGIN - 2; }

float frand() { return random(-1000, 1001) / 1000.0f; }   // -1..1

// ---------- solid ----------
void solidTarget(int slot, float gx, float gy, float &tx, float &ty) {
  int r = slot / SOLID_COLS, c = slot % SOLID_COLS;
  float bw = ((SOLID_COLS - 1) * SOLID_SPACING + SOLID_SPACING * 0.5f) * 0.5f;
  float bh = (SOLID_ROWS - 1) * SOLID_SPACING * 0.866f * 0.5f;
  float minX = wallL() + bw, maxX = wallR() - bw;
  float minY = wallT() + bh, maxY = wallB() - bh;
  float gcx = constrain(gx, -1.0f, 1.0f), gcy = constrain(gy, -1.0f, 1.0f);
  float cx = minX + (gcx + 1.0f) * 0.5f * (maxX - minX);   // block rests on the downhill side
  float cy = minY + (gcy + 1.0f) * 0.5f * (maxY - minY);
  tx = cx + (c - (SOLID_COLS - 1) * 0.5f) * SOLID_SPACING + ((r & 1) ? 0.25f : -0.25f) * SOLID_SPACING;
  ty = cy + (r - (SOLID_ROWS - 1) * 0.5f) * SOLID_SPACING * 0.866f;
}

void assignSlots() {
  // Sort by y into rows, then by x inside each row, so freezing looks natural.
  int ord[NUM_PARTICLES];
  for (int i = 0; i < NUM_PARTICLES; i++) ord[i] = i;
  for (int i = 1; i < NUM_PARTICLES; i++) {            // insertion sort on y
    int k = ord[i], j = i - 1;
    while (j >= 0 && p[ord[j]].y > p[k].y) { ord[j + 1] = ord[j]; j--; }
    ord[j + 1] = k;
  }
  for (int row = 0; row < SOLID_ROWS; row++) {          // insertion sort on x per row
    int s = row * SOLID_COLS;
    for (int i = s + 1; i < s + SOLID_COLS; i++) {
      int k = ord[i], j = i - 1;
      while (j >= s && p[ord[j]].x > p[k].x) { ord[j + 1] = ord[j]; j--; }
      ord[j + 1] = k;
    }
  }
  for (int k = 0; k < NUM_PARTICLES; k++) slotOf[ord[k]] = k;
}

void stepSolid(float gx, float gy) {
  for (int i = 0; i < NUM_PARTICLES; i++) {
    float tx, ty;
    solidTarget(slotOf[i], gx, gy, tx, ty);
    p[i].vx += (tx - p[i].x) * SOLID_SPRING;
    p[i].vy += (ty - p[i].y) * SOLID_SPRING;
    p[i].vx = p[i].vx * SOLID_DAMP + frand() * SOLID_JITTER;
    p[i].vy = p[i].vy * SOLID_DAMP + frand() * SOLID_JITTER;
    p[i].x = constrain(p[i].x + p[i].vx, wallL(), wallR());
    p[i].y = constrain(p[i].y + p[i].vy, wallT(), wallB());
  }
}

// ---------- liquid ----------
void stepLiquid(float gx, float gy) {
  const float ax = gx * GRAVITY_SCALE;
  const float ay = gy * GRAVITY_SCALE;
  const float H2 = H * H;
  const int count = NUM_PARTICLES;

  for (int i = 0; i < count; i++) { p[i].vx += ax; p[i].vy += ay; }

  // viscosity (each pair once)
  for (int i = 0; i < count; i++) {
    for (int j = i + 1; j < count; j++) {
      float dx = p[j].x - p[i].x, dy = p[j].y - p[i].y;
      float d2 = dx * dx + dy * dy;
      if (d2 < H2 && d2 > 1e-6f) {
        float d = sqrtf(d2), q = d / H, nx = dx / d, ny = dy / d;
        float u = (p[i].vx - p[j].vx) * nx + (p[i].vy - p[j].vy) * ny;
        if (u > 0) {
          float I = (1.0f - q) * (VISC_SIGMA * u + VISC_BETA * u * u);
          p[i].vx -= 0.5f * I * nx; p[i].vy -= 0.5f * I * ny;
          p[j].vx += 0.5f * I * nx; p[j].vy += 0.5f * I * ny;
        }
      }
    }
  }

  for (int i = 0; i < count; i++) {
    p[i].px = p[i].x; p[i].py = p[i].y;
    p[i].x += p[i].vx; p[i].y += p[i].vy;
  }

  // double density relaxation (pressure)
  for (int i = 0; i < count; i++) {
    float rho = 0, rhoNear = 0;
    for (int j = 0; j < count; j++) {
      if (j == i) continue;
      float dx = p[j].x - p[i].x, dy = p[j].y - p[i].y;
      float d2 = dx * dx + dy * dy;
      if (d2 < H2) {
        float q = 1.0f - sqrtf(d2) / H;
        rho += q * q; rhoNear += q * q * q;
      }
    }
    float P = STIFFNESS * (rho - REST_DENSITY);
    float PNear = STIFFNESS_NEAR * rhoNear;
    float sx = 0, sy = 0;
    for (int j = 0; j < count; j++) {
      if (j == i) continue;
      float dx = p[j].x - p[i].x, dy = p[j].y - p[i].y;
      float d2 = dx * dx + dy * dy;
      if (d2 < H2 && d2 > 1e-6f) {
        float d = sqrtf(d2), q = 1.0f - d / H;
        float D = P * q + PNear * q * q;
        float nx = dx / d, ny = dy / d;
        p[j].x += 0.5f * D * nx; p[j].y += 0.5f * D * ny;
        sx -= 0.5f * D * nx;     sy -= 0.5f * D * ny;
      }
    }
    p[i].x += sx; p[i].y += sy;
  }

  // walls, then velocity from actual displacement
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

// ---------- gas ----------
void stepGas(float gx, float gy) {
  for (int i = 0; i < NUM_PARTICLES; i++) {
    p[i].vx += gx * GAS_GRAVITY;
    p[i].vy += gy * GAS_GRAVITY;

    float s = sqrtf(p[i].vx * p[i].vx + p[i].vy * p[i].vy);
    if (s < 0.05f) {                       // stalled: kick in a random direction
      p[i].vx = frand(); p[i].vy = frand();
    } else {
      float k = 1.0f + (GAS_SPEED - s) / s * GAS_THERMOSTAT;
      p[i].vx *= k; p[i].vy *= k;
    }

    p[i].x += p[i].vx;
    p[i].y += p[i].vy;
    if (p[i].x < wallL()) { p[i].x = 2 * wallL() - p[i].x; p[i].vx =  fabsf(p[i].vx); }
    if (p[i].x > wallR()) { p[i].x = 2 * wallR() - p[i].x; p[i].vx = -fabsf(p[i].vx); }
    if (p[i].y < wallT()) { p[i].y = 2 * wallT() - p[i].y; p[i].vy =  fabsf(p[i].vy); }
    if (p[i].y > wallB()) { p[i].y = 2 * wallB() - p[i].y; p[i].vy = -fabsf(p[i].vy); }
    p[i].x = constrain(p[i].x, wallL(), wallR());
    p[i].y = constrain(p[i].y, wallT(), wallB());
  }

  // elastic collisions between particles (equal mass: swap the normal components)
  const float minD = 2.0f;
  for (int i = 0; i < NUM_PARTICLES; i++) {
    for (int j = i + 1; j < NUM_PARTICLES; j++) {
      float dx = p[j].x - p[i].x, dy = p[j].y - p[i].y;
      float d2 = dx * dx + dy * dy;
      if (d2 < minD * minD && d2 > 1e-6f) {
        float d = sqrtf(d2), nx = dx / d, ny = dy / d;
        float rel = (p[i].vx - p[j].vx) * nx + (p[i].vy - p[j].vy) * ny;
        if (rel > 0) {
          p[i].vx -= rel * nx; p[i].vy -= rel * ny;
          p[j].vx += rel * nx; p[j].vy += rel * ny;
        }
        float half = (minD - d) * 0.5f;
        p[i].x -= nx * half; p[i].y -= ny * half;
        p[j].x += nx * half; p[j].y += ny * half;
      }
    }
  }
}

// ---------- phase control ----------
void enterPhase(Phase next) {
  phase = next;
  if (next == SOLID) {
    assignSlots();                         // freeze: each particle picks a slot
  } else if (next == LIQUID) {
    for (int i = 0; i < NUM_PARTICLES; i++) {   // melt: a little thermal motion
      p[i].vx += frand() * 0.3f;
      p[i].vy += frand() * 0.3f;
    }
  } else {
    for (int i = 0; i < NUM_PARTICLES; i++) {   // boil: random direction and speed
      float a = random(0, 628) / 100.0f;
      float s = GAS_SPEED * (0.5f + random(0, 1000) / 1000.0f);
      p[i].vx = cosf(a) * s;
      p[i].vy = sinf(a) * s;
    }
  }
}

void stepSim(float gx, float gy) {
  if (phase == SOLID)       stepSolid(gx, gy);
  else if (phase == LIQUID) stepLiquid(gx, gy);
  else                      stepGas(gx, gy);
}

void initSim(float gx, float gy) {
  for (int i = 0; i < NUM_PARTICLES; i++) {
    slotOf[i] = i;
    solidTarget(i, gx, gy, p[i].x, p[i].y);
    p[i].px = p[i].x; p[i].py = p[i].y;
    p[i].vx = 0; p[i].vy = 0;
  }
  phase = SOLID;
}
// ---- PHYSICS END -----------------------------------------------------------

float gxFilt = 0.0f, gyFilt = 1.0f;   // smoothed gravity direction (start: down)
unsigned long labelUntil = 0;         // show the phase name until this time

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  delay(100);

  Wire.begin();
  Wire.setClock(400000);

  u8g2.begin();
  u8g2.setFont(u8g2_font_5x7_tr);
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
  initSim(gxFilt, gyFilt);
  labelUntil = millis() + 1500;
}

void loop() {
  static bool lastButtonState = HIGH;
  static unsigned long lastPress = 0;
  bool currentButtonState = digitalRead(BUTTON_PIN);

  if (lastButtonState == HIGH && currentButtonState == LOW && millis() - lastPress > 200) {
    enterPhase((Phase)((phase + 1) % 3));   // SOLID -> LIQUID -> GAS -> SOLID ...
    labelUntil = millis() + 1500;
    lastPress = millis();
  }
  lastButtonState = currentButtonState;

  xyzFloat g = myMPU9250.getGValues();

  // Same axis mapping as before (sensor mounted perpendicular to the screen).
  // If things move toward the wrong side, flip the sign(s) here.
  float gx = -g.y;
  float gy = -g.x;

  // Low-pass filter so nothing jitters with sensor noise
  gxFilt += 0.2f * (gx - gxFilt);
  gyFilt += 0.2f * (gy - gyFilt);

  stepSim(gxFilt, gyFilt);

  u8g2.clearBuffer();
  u8g2.drawFrame(BOX_MARGIN - 1, BOX_MARGIN - 1, SCREEN_WIDTH - 2 * (BOX_MARGIN - 1), SCREEN_HEIGHT - 2 * (BOX_MARGIN - 1));
  for (int i = 0; i < NUM_PARTICLES; i++) {
    int x = (int)(p[i].x + 0.5f), y = (int)(p[i].y + 0.5f);
    if (phase == GAS) u8g2.drawPixel(x, y);
    else              u8g2.drawDisc(x, y, 1);
  }
  if (millis() < labelUntil) {
    u8g2.setDrawColor(0);                       // clear a small box so the text is readable
    u8g2.drawBox(4, 4, 38, 9);
    u8g2.setDrawColor(1);
    u8g2.drawStr(6, 11, PHASE_NAMES[phase]);
  }
  u8g2.sendBuffer();
}
