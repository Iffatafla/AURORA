# Jalankan semua analisis berurutan. Buka file ini di VS Code lalu klik "Run Python File" (segitiga kanan atas).
# Keluaran ditampilkan di terminal dan disimpan ke ../hasil/hasil_run.txt.
import os, sys, runpy, io, contextlib, time
D = os.path.dirname(os.path.abspath(__file__)); os.chdir(D); sys.path.insert(0, D)
SKRIP = ['data.py', 'fit.py', 'stat.py', 'sim.py', 'bat.py', 'inject_new.py', 'inject_bat.py', 'leak.py', 'f1cmp.py']
HASIL = os.path.join(os.path.dirname(D), 'hasil', 'hasil_run.txt')
out = open(HASIL, 'w', encoding='utf-8')
class Tee(io.TextIOBase):
    def write(self, s): sys.__stdout__.write(s); out.write(s); return len(s)
with contextlib.redirect_stdout(Tee()):
    print('AURORA - hasil run', time.strftime('%Y-%m-%d %H:%M'), '| Python', sys.version.split()[0])
    for s in SKRIP:
        print('\n' + '=' * 70 + f'\n### {s}\n' + '=' * 70, flush=True)
        t0 = time.time()
        try: runpy.run_path(s, run_name='__main__')
        except Exception as e: print(f'!! GAGAL: {type(e).__name__}: {e}')
        print(f'(selesai {time.time()-t0:.1f} s)')
out.close()
print('\nTersimpan di', HASIL)
