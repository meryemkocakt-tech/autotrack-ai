"""Tek cizgide yon tutma (tek_cizgi_tut) - Esma, 6 Aralik.

16:35 kaydi: sag virajda direksiyon -0,15 iken cizgi sayisi 1'e dustu, yanal olcum
-0,16 -> -0,31 zipladi, direksiyon +0,19'a (sola) dondu, 0,4 sn sonra serit kayboldu.
"""
import unittest

from pid_controller import PIDController

DT = 0.05


def p_only(**kw):
    return PIDController(Kp=1.0, Ki=0.0, Kd=0.0, filter_window=1, **kw)


def run(pid, adimlar, t0=0.0):
    out, t = [], t0
    for hata, cizgi in adimlar:
        out.append(pid.compute(hata, cizgi, t))
        t += DT
    return out


class TestTekCizgi(unittest.TestCase):
    def test_varsayilan_kapali(self):
        out = run(p_only(), [(0.15, 2), (-0.20, 1)])
        self.assertAlmostEqual(out[1], 0.20)

    def test_tek_cizgide_ters_donmez(self):
        out = run(p_only(tek_cizgi_tut=0.5), [(0.15, 2), (-0.20, 1), (-0.25, 1)])
        self.assertAlmostEqual(out[1], -0.15)
        self.assertAlmostEqual(out[2], -0.15)

    def test_ayni_yon_aynen_gecer(self):
        out = run(p_only(tek_cizgi_tut=0.5), [(0.15, 2), (0.30, 1)])
        self.assertAlmostEqual(out[1], -0.30)

    def test_iki_cizgide_ters_yon_gecer(self):
        out = run(p_only(tek_cizgi_tut=0.5), [(0.15, 2), (-0.20, 2)])
        self.assertAlmostEqual(out[1], 0.20)

    def test_sure_dolunca_birakir(self):
        adim = [(0.15, 2)] + [(-0.20, 1)] * 13          # 0,65 s tek cizgi
        out = run(p_only(tek_cizgi_tut=0.5), adim)
        self.assertAlmostEqual(out[10], -0.15)          # 0,45 s: hala tutuyor
        self.assertAlmostEqual(out[-1], 0.20)           # 0,6 s sonra yeni komut

    def test_kucuk_komut_tutulmaz(self):
        out = run(p_only(tek_cizgi_tut=0.5), [(0.05, 2), (-0.20, 1)])
        self.assertAlmostEqual(out[1], 0.20)            # duzde kucuk duzeltme

    def test_iki_cizgi_gelince_sayac_sifirlanir(self):
        adim = [(0.15, 2)] + [(-0.20, 1)] * 6 + [(0.15, 2)] + [(-0.20, 1)] * 6
        out = run(p_only(tek_cizgi_tut=0.5), adim)
        self.assertAlmostEqual(out[-1], -0.15)          # yeni tek cizgi bolumu: yine tutuluyor

    def test_cizgi_kaybi_eskisi_gibi(self):
        pid = p_only(tek_cizgi_tut=0.5, hold_lost=0.3)
        out = run(pid, [(0.15, 2), (None, 0)])
        self.assertAlmostEqual(out[1], -0.15)

    def test_1635_viraji(self):
        # 18,2-18,8 sn: direksiyon -0,15 iken tek cizgide sola donmeye calisiyordu
        pid = PIDController(Kp=0.8, Ki=0.05, Kd=0.2, filter_window=3, hold_lost=0.3,
                            d_jump=0.10, d_tau=0.10, d_max=0.15, tek_cizgi_tut=0.5)
        hata = [(0.20, 2)] * 6 + [(-0.30, 1), (-0.20, 1), (-0.25, 1), (-0.22, 1)]
        out = run(pid, hata)
        self.assertLess(out[5], -0.1)
        for o in out[6:]:
            self.assertLessEqual(o, 0.0)                # sola donmedi


if __name__ == "__main__":
    unittest.main()
