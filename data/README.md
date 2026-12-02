# Data logging

Log serial node TX (ESP32), satu baris per detik, format CSV tanpa header.
Urutan 32 kolom didefinisikan di `analisis/seg.py` (variabel `H`); yang dipakai
analisis antara lain `t`, `duty`, `V_bat`, `I_bat`, `I_main`, `P_main`, `lux_lamp`,
dan `label` (kode anomali yang ditulis *firmware*).
Integritas berkas dapat diperiksa dengan `sha256sum -c SHA256SUMS.txt`.

| Berkas | Sesi | Dipakai oleh | Peran |
|---|---|---|---|
| `sesiD_28Nov.txt` | D, 28 Nov | `data.py` | data latih |
| `sesiD2_28Nov.txt` | D2, 28 Nov | `data.py` | latih (baris < 1132) dan validasi (≥ 1132) |
| `sesiE_27Nov.txt` | E, 27 Nov | `data.py` | data uji (baris 870–2071) |
| `sesiE_28Nov.txt` | E, 28 Nov (PIR terputus-putus) | `data.py` | data uji |
| `f1_28Nov.txt` | F1, 28 Nov | `data.py`, `sim.py` | replay offline gangguan lampu |
| `f2_28Nov.txt` | F2, 28 Nov | `data.py`, `sim.py` | replay offline gangguan beban |
| `sesiF1_29Nov.txt` | F1, 29 Nov | `f1cmp.py` | gangguan lampu online, persistensi 10 s |
| `sesiF1_30Nov.txt` | F1, 30 Nov | `f1cmp.py` | gangguan lampu online, persistensi 3 s |
| `sesiF2_29Nov.txt` | F2, 29 Nov | `f1cmp.py` | gangguan beban online, persistensi 10 s |
| `sesiF2_30Nov.txt` | F2, 30 Nov | `f1cmp.py` | gangguan beban online, persistensi 3 s |

Ground truth sesi F1/F2 ditentukan dari besaran fisik:
F1 = duty ≥ 5 % dan lux < 50; F2 = duty ≥ 5 % dan P_main < 3 W.
