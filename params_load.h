// Model beban v3 (29 Nov 2026) - lampu BARU (duty 40 % ~ 22,5 W, 50 % ~ 25 W)
// subsistem : load
// z = P_main [W] ; u = [duty, duty*(V_main - LOAD_VREF)] ; dt = 1.000 s ; decimate = 1
//   Input ke-2 BARU: daya lampu bergantung tegangan (40 %: 22,6 W @12,7 V ; 13,3 W @11,46 V).
//   Tanpa suku V, NIS rata-rata set test = 13,9 (bias saat V turun); dengan suku V = 3,1.
// aktif bila: duty>=0.05   <- firmware HARUS memakai kondisi yang sama
// sampel dilewati bila: lora_tx = 1
// cek beku : I_main ; N = 60 tick identik (run konstan terpanjang data normal = 37 s)
// data      : train = sesiD_28Nov (semua potongan) + potongan sesiD gagal di awal file sesiD2_28Nov
//             val   = sesiD2_28Nov (bagian D2)   -> ambang
//             test  = sesiE_28Nov (langkah 1-6 + PIR terpotong) + sesiE_27Nov (bagian PIR)
// ambang    : titik = 1,5 x persentil 99,9 NIS val ; jendela dari rata-rata-10 train+val
// alarm palsu set test (logika L4 lengkap, gerbang 25 %): 0 detik / 2603 detik lampu menyala
#pragma once
#include <stdint.h>
#include "kf_core.h"

constexpr int   LOAD_NU   = 2;
constexpr float LOAD_VREF = 12.7f;   // tegangan acuan suku V [V]
constexpr KFParams<2> LOAD = {
  0.10975696f,  // A
  { 47.023657f, 15.40494f },  // B: [duty (W per satuan duty), duty*(V-12,7) (W per duty per V)]
  1.0811731f,  // C
  0.011470788f,  // Q
  0.0020197961f,  // R
  230.8f,  // ambang NIS
  3,  // sampel berturut-turut (29 Nov: 10 -> 3)
  1,  // decimation (tick dasar per langkah filter)
  1000,  // dt [ms]
  10,  // panjang jendela rata-rata NIS
  7.3994978f,  // ambang atas rata-rata NIS (bias / noise)
  0.00011113012f  // ambang bawah rata-rata NIS (sensor beku)
};
constexpr int LOAD_FLAT_N = 60;
constexpr float LOAD_TAU_S = 0.45259378f;
