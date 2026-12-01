// Host-Test fuer lib/LineDetector.   Bauen:  g++ -O2 -I../../lib/LineDetector line_test.cpp ../../lib/LineDetector/LineDetector.cpp -o line_test
#include "LineDetector.h"
#include <cstdio>
#include <cstdlib>
#include <random>
#include <algorithm>
using namespace std;
static const float DEG = 0.017453292519943295f;
static float AMap(float a) { return 180.0f - fmodf(fmodf(180.0f - a, 360.0f) + 360.0f, 360.0f); }

struct Surf { const char *name; float fl, wh, noise; };
static mt19937 g(42);

struct World
{
    LineDetector det;
    Surf s; uint32_t t = 0;
    float simChord = LINE_FRONT_CHORD;   // wahre Geometrie der Simulation
    float px[48], py[48];
    float drift = 0;                     // additiver Boden-Drift [mV]
    int spikeSensor = -1; float spikeAmt = 0;
    int stuckSensor = -1;
    void geom()
    {
        for (int i = 0; i < 48; i++) {
            float a = AMap(i * 7.5f); float r = 1.f;
            if (i <= 2 || i >= 46) r = simChord / cosf(a * DEG);
            px[i] = r * sinf(a * DEG); py[i] = r * cosf(a * DEG);
        }
    }
    // Linie als Halbebene: theta Richtung zur Linie, d Abstand zur Mitte (d>=1: keine Linie)
    void step(float theta, float d)
    {
        uint16_t v[48]; normal_distribution<float> nz(0, s.noise);
        for (int i = 0; i < 48; i++) {
            float pos = px[i] * sinf(theta * DEG) + py[i] * cosf(theta * DEG);
            float sg = 1.f / (1.f + expf(-6.f * (pos - d) / 0.05f));
            float x = s.fl + drift + (s.wh - s.fl) * sg + nz(g);
            if (i == spikeSensor) x += spikeAmt;
            if (i == stuckSensor) x = s.wh;
            v[i] = (uint16_t)max(0.f, min(3300.f, x));
        }
        t += 1000; det.update(v, t);
    }
    void idle(int n) { for (int i = 0; i < n; i++) step(0, 5.f); }
};

int main()
{
    Surf S[] = {
        {"hell   (1400 -> 3300)", 1400, 3300, 40},
        {"dunkel ( 300 -> 2500)", 300, 2500, 30},
        {"matt   ( 800 -> 1900)", 800, 1900, 40},
        {"schwach(1200 -> 1800)", 1200, 1800, 40},
        {"sehr schwach (1000 -> 1450)", 1000, 1450, 30},
    };
    printf("=== 1) Start ohne Linie, dann 2000 zufaellige Linienlagen (Winkel, Abstand) ===\n");
    for (auto &s : S) {
        World w; w.s = s; w.geom();
        // Kalibrierzeit: waehrend LINE_INIT_MS darf nie "present" kommen
        int falseInit = 0; for (int k = 0; k < 400; k++) { w.step(0, 5.f); if (w.det.result().present) falseInit++; }
        int falseIdle = 0; for (int k = 0; k < 3000; k++) { w.step(0, 5.f); if (w.det.result().present) falseIdle++; }
        // erste Linie (Peak noch nicht gelernt)
        float firstD = -1;
        { float theta = 40; for (int k = 0; k < 60; k++) w.step(theta, 0.2f); firstD = w.det.result().depth; w.idle(300); }
        double eA = 0, eD = 0; int miss = 0, n = 0; float worstA = 0;
        for (int tr = 0; tr < 2000; tr++) {
            float theta = (float)(rand() % 3600) / 10.f - 180.f;
            float d = -0.6f + 1.5f * (rand() % 1000) / 1000.f;          // -0.6 .. 0.9 ... bei Front erst ab ~0.855 sichtbar
            bool visible = true;
            // Linie noch ausserhalb aller Sensoren? (Frontsensoren sitzen bei 0.855)
            float maxp = -9; for (int i = 0; i < 48; i++) maxp = max(maxp, w.px[i] * sinf(theta * DEG) + w.py[i] * cosf(theta * DEG));
            if (d > maxp - 0.03f) visible = false;
            for (int k = 0; k < 25; k++) w.step(theta, d);
            LineResult r = w.det.result();
            float dTrue = (1 - d) * 0.5f;
            if (visible) { if (!r.present) miss++; else { float ea = fabsf(AMap(r.angle - theta)); eA += ea; worstA = max(worstA, ea); eD += fabsf(r.depth - dTrue); n++; } }
            else if (r.present) { /* zu frueh gemeldet */ }
            w.idle(60);
        }
        printf("%-28s Start-Fehlalarm %d/400, Ruhe-Fehlalarm %d/3000, 1. Linie depth(d=.2)=%.2f (Soll .40) | verpasst %d, Winkel %.1f deg (max %.0f), Tiefe %.3f\n",
               s.name, falseInit, falseIdle, firstD, miss, n ? eA / n : 0, worstA, n ? eD / n : 0);
    }

    printf("\n=== 2) Robustheit ===\n");
    { // Drift: Untergrund wird um 400 mV heller (30 s), keine Linie
        World w; w.s = S[2]; w.geom(); w.idle(500); int fa = 0;
        for (int k = 0; k < 30000; k++) { w.drift = 400.f * k / 30000.f; w.step(0, 5.f); if (w.det.result().present) fa++; }
        printf("Boden-Drift +400 mV in 30 s: Fehlalarme %d/30000 (Floor-Tracking)\n", fa);
    }
    { // Sprung: Untergrund schlagartig +300 mV (Schatten/Licht)
        World w; w.s = S[2]; w.geom(); w.idle(500); w.drift = 300; int fa = 0, k;
        for (k = 0; k < 5000; k++) { w.step(0, 5.f); if (w.det.result().present) fa++; }
        printf("Boden-Sprung +300 mV: Fehlalarm-Zyklen %d/5000 (danach adaptiert: %s)\n", fa, w.det.result().present ? "NEIN" : "ja");
    }
    { // grosser Sprung: +900 mV (z. B. Roboter hochgehoben / Fremdlicht) -> Ring komplett "an"
        World w; w.s = S[2]; w.geom(); w.idle(500); w.drift = 900; int fa = 0, k;
        for (k = 0; k < 6000; k++) { w.step(0, 5.f); if (w.det.result().present) fa++; }
        printf("Boden-Sprung +900 mV: Fehlalarm-Zyklen %d/6000, danach present=%d\n", fa, w.det.result().present);
    }
    { // Einzelner Spike (1 Zyklus) auf einem Sensor
        World w; w.s = S[1]; w.geom(); w.idle(500); int fa = 0;
        for (int k = 0; k < 1000; k++) { w.spikeSensor = (k % 50 == 0) ? 10 : -1; w.spikeAmt = 2000; w.step(0, 5.f); if (w.det.result().present) fa++; }
        printf("Einzel-Spike 2000 mV (1 Zyklus, 20x): Fehlalarm-Zyklen %d\n", fa);
    }
    { // Defekter Sensor dauerhaft hell
        World w; w.s = S[1]; w.geom(); w.idle(500); w.stuckSensor = 20; int onStart = 0, onEnd = 0;
        for (int k = 0; k < 6000; k++) { w.step(0, 5.f); if (k < 2000 && w.det.result().present) onStart++; if (k >= 4500 && w.det.result().present) onEnd++; }
        printf("Sensor 20 dauerhaft hell: erste 2 s present %d Zyklen, nach 4.5 s present %d Zyklen\n", onStart, onEnd);
    }
    { // Geometriefehler: Simulation hat Frontsehne 0.80 statt 0.855
        World w; w.s = S[0]; w.simChord = 0.80f; w.geom(); w.idle(500);
        double eD = 0; int n = 0;
        for (int tr = 0; tr < 500; tr++) { float theta = (float)(rand() % 400) / 10.f - 20.f; float d = 0.0f + 0.7f * (rand() % 1000) / 1000.f;
            for (int k = 0; k < 25; k++) w.step(theta, d); if (w.det.result().present) { eD += fabsf(w.det.result().depth - (1 - d) * .5f); n++; } w.idle(60); }
        printf("Frontsehne 0.80 statt 0.855 (Layoutfehler 5 %%): Tiefenfehler vorne %.3f\n", n ? eD / n : 0);
    }
    { // Untergrundwechsel: dunkel -> hell (Reset per Spielstart)
        World w; w.s = S[1]; w.geom(); w.idle(500); for (int k = 0; k < 50; k++) w.step(0, 0.2f); w.idle(100);
        w.s = S[0]; w.det.reset(true); int fa = 0; for (int k = 0; k < 800; k++) { w.step(0, 5.f); if (w.det.result().present) fa++; }
        for (int k = 0; k < 40; k++) w.step(90, 0.3f);
        printf("Untergrundwechsel + reset(): Fehlalarm %d, danach Linie erkannt: %s (Winkel %.0f, depth %.2f)\n", fa, w.det.result().present ? "ja" : "NEIN", w.det.result().angle, w.det.result().depth);
    }
    printf("\n=== 3) Randfaelle ===\n");
    { World w; w.s = S[2]; w.geom(); w.idle(500);
      for (int k = 0; k < 40; k++) w.step(0, -2.f); printf("Ganzer Ring an: present=%d count=%d depth=%.2f\n", w.det.result().present, w.det.result().count, w.det.result().depth);
      w.idle(100);
      for (int k = 0; k < 40; k++) w.step(180, 0.8855f); printf("Linie hinten, Beruehrung: depth=%.2f angle=%.0f\n", w.det.result().depth, w.det.result().angle);
      w.idle(100);
      for (int k = 0; k < 40; k++) w.step(0, 0.84f); printf("Linie vorne, erste Beruehrung: present=%d depth=%.3f angle=%.0f (Soll ~0.08)\n", w.det.result().present, w.det.result().depth, w.det.result().angle);
      w.idle(100);
      for (int k = 0; k < 40; k++) w.step(-8, 0.5f); printf("Linie vorne-links (Winkel -8), d=0.5: angle=%.0f depth=%.3f (Soll .25)\n", w.det.result().angle, w.det.result().depth);
    }
    return 0;
}
