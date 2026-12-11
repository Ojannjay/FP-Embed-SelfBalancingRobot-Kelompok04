#include <Preferences.h>
#include "bot.h"

Params prm;
static Preferences simpanan;

// Namespace "bot2": sengaja baru supaya nilai lama dari firmware GY-25 (mis. deadzone 95) tidak ikut termuat.
void simpanNilai() {
  simpanan.begin("bot2", false);
  simpanan.putFloat("p", prm.kp);   simpanan.putFloat("i", prm.ki);   simpanan.putFloat("d", prm.kd);
  simpanan.putFloat("s", prm.setpoint);
  simpanan.putInt("z", prm.deadzone); simpanan.putFloat("n", prm.dzBand);
  simpanan.putFloat("v", prm.kv);   simpanan.putFloat("y", prm.kvTau);
  simpanan.putFloat("f", prm.gyroLp);
  simpanan.putFloat("j", prm.sudutMaju); simpanan.putInt("b", prm.pwmBelok);
  simpanan.putInt("h", prm.pwmFreq);
  simpanan.putInt("u", prm.axUp);   simpanan.putInt("q", prm.axFwd);
  simpanan.end();
}

void muatNilai() {
  simpanan.begin("bot2", true);
  prm.kp = simpanan.getFloat("p", prm.kp); prm.ki = simpanan.getFloat("i", prm.ki); prm.kd = simpanan.getFloat("d", prm.kd);
  prm.setpoint = simpanan.getFloat("s", prm.setpoint);
  prm.deadzone = simpanan.getInt("z", prm.deadzone); prm.dzBand = simpanan.getFloat("n", prm.dzBand);
  prm.kv = simpanan.getFloat("v", prm.kv); prm.kvTau = simpanan.getFloat("y", prm.kvTau);
  prm.gyroLp = simpanan.getFloat("f", prm.gyroLp);
  prm.sudutMaju = simpanan.getFloat("j", prm.sudutMaju); prm.pwmBelok = simpanan.getInt("b", prm.pwmBelok);
  prm.pwmFreq = simpanan.getInt("h", prm.pwmFreq);
  prm.axUp = simpanan.getInt("u", prm.axUp); prm.axFwd = simpanan.getInt("q", prm.axFwd);
  simpanan.end();
}
