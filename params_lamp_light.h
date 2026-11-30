// Model cahaya lampu v3 (29 Nov 2026) - lampu BARU
// subsistem : lamp_light
// z = lux_lamp ; u = [duty] ; dt = 1.000 s ; decimate = 1
// aktif bila: duty>=0.05   <- firmware HARUS memakai kondisi yang sama
// sampel dilewati bila: (tidak ada)
// cek beku : lux_lamp ; N = 300 tick identik (lampu baru sangat stabil: run konstan normal sampai 177 s)
// data      : sama dengan params_load.h (train sesiD_28Nov, val D2_28Nov, test E_28Nov + E_27Nov PIR)
// ambang    : titik = 1,5 x persentil 99,9 NIS val
// alarm palsu set test (logika L4 lengkap, gerbang 25 %): 0 detik / 2603 detik lampu menyala
#pragma once
#include <stdint.h>
#include "kf_core.h"

constexpr int LAMP_LIGHT_NU = 1;
constexpr KFParams<1> LAMP_LIGHT = {
  0.0657791f,  // A
  { 970.42086f },  // B (satu per input)
  10.708072f,  // C
  14.83715f,  // Q
  0.04307325f,  // R
  57.6f,  // ambang NIS
  3,  // sampel berturut-turut (29 Nov: 10 -> 3)
  1,  // decimation (tick dasar per langkah filter)
  1000,  // dt [ms]
  10,  // panjang jendela rata-rata NIS
  12.9936f,  // ambang atas rata-rata NIS (di atas batas potong 10,828 -> praktis nonaktif)
  0.0038816257f  // ambang bawah rata-rata NIS (sensor beku)
};
constexpr int LAMP_LIGHT_FLAT_N = 300;
constexpr float LAMP_LIGHT_TAU_S = 0.36745075f;
