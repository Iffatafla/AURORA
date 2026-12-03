# Log C-501 (lampu lama)

Log yang dipakai pengujian algoritma pada C-501 (Tabel 5.1 laporan).
Format sama dengan log C-601 (CSV tanpa header, satu baris per detik).
Pada log ini kolom NTC3/T_LM75/lux sebagian bernilai `NA` karena versi *logger* lama.
Baris awal `siangA2_3Nov.txt` memuat beberapa byte rusak dari serial; baca dengan `errors='replace'`.

| Berkas | Log (Tabel 5.1) | Tanggal | Durasi | Peran |
|---|---|---|---|---|
| `siangA_2Nov.txt` | Siang A | 2 Nov | 40 menit | Latih PV |
| `siangA2_3Nov.txt` | Siang A2 | 3 Nov | 21 menit | Validasi PV |
| `siangB_3Nov.txt` | Siang B | 3 Nov | 31 menit | Uji normal PV |
| `siangC_3Nov.txt` | Siang C | 3 Nov | 40 menit | Gangguan: panel ditutup 6 kali × 180 s |
| `malamD_4Nov.txt` | Malam D | 4 Nov | 45 menit | Latih (t < 2055 s) dan validasi beban/lampu |
| `malamD2_4Nov.txt` | Malam D2 | 4 Nov | 20 menit | Uji normal beban/lampu; dasar injeksi sintetis |
| `F1_2Nov.txt` | F1 | 2 Nov | 9 menit | Gangguan: sensor lampu ditutup 2 kali × 90 s |
| `F2_1Nov.txt` | F2 | 1 Nov | 13 menit | Gangguan: kabel lampu dicabut 2 kali × 118 s |

Nama berkas diganti dari nama aslinya (mis. `sesiA_2 Nov.txt`, `fault load.txt`); isinya tidak diubah.
Log "Siang 18 Nov" (uji model baterai 12,06–13,5 V) belum disertakan.
