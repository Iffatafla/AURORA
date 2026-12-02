# AURORA – Analisis Deteksi Anomali (C-601)

Kode Python dan data logging untuk mereproduksi parameter *Kalman filter* + NIS dan seluruh hasil evaluasi pada laporan C-601 (lampu baru, *firmware* `AURORA_TX_E32_C601`).

**Firmware final yang digunakan pada C-601:** [`AURORA_TX_E32_C601.ino`](https://github.com/Iffatafla/AURORA/blob/main/AURORA_TX_E32_C601.ino)

## Struktur

```text
analisis/          skrip Python
  jalankan_semua.py  menjalankan seluruh analisis berurutan
  params.json        parameter model L3 acuan (dipakai sim.py)
data/              log serial ESP32 (CSV, 1 Hz) + SHA256SUMS.txt
hasil/hasil_run.txt  keluaran acuan dari jalankan_semua.py
```

## Cara menjalankan

Python 3.9+ dengan numpy (lihat `requirements.txt`).

```bash
pip install -r requirements.txt
python analisis/jalankan_semua.py
```

Keluaran tampil di terminal dan disimpan ke `hasil/hasil_run.txt`
(menimpa berkas acuan; bandingkan dengan `git diff`). Waktu jalan ± 40 s.

## Isi skrip dan hasil di laporan

| Skrip | Fungsi | Hasil di laporan |
|---|---|---|
| `seg.py` | pembaca log CSV | – |
| `data.py` | pembagian data latih/validasi/uji | jumlah detik 2.649 / 891 / 2.603 |
| `kfi.py` | identifikasi KF skalar (A, B, C, Q, R) dan detektor NIS | – |
| `fit.py` | fitting model beban & lampu, ambang NIS | Tabel parameter L3, NIS uji 13,90 → 3,13 |
| `stat.py` | model statis P(d, V) dan lux(d) | P ≈ 1,19 + 0,5286·d + 0,1818·d·(V−12,7); lux ≈ 10,82·d |
| `sim.py` | simulasi L3 + aturan rasio (konfigurasi A–D) | tabel alarm palsu, F1 replay 0,800/0,809 |
| `bat.py` | model baterai v2.1 dan aturan lewati sampel | parameter baterai, alarm palsu 109 → 0 |
| `inject_new.py` | injeksi gangguan sintetis beban & lampu | Tabel injeksi C-601 (beban, lampu) |
| `inject_bat.py` | injeksi gangguan sintetis V_bat | Tabel injeksi C-601 (V_bat) |
| `leak.py` | injeksi arus bocor saat duty 0 | LOAD_LEAKAGE 93–100 % |
| `f1cmp.py` | F1 per detik dari label *firmware* (online) | F1 0,891/0,969, F2 0,868/0,959 |

`fit.py` menulis parameter hasil fitting ke `analisis/params_fit_baru.json`
dan tidak menimpa `params.json`, sehingga acuan tetap sama dengan laporan.
