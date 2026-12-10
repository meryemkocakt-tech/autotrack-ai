import math
import time
from collections import deque

class PIDController:
    """
    AutoTrack AI - Yanal Hata için Filtreli PID Direksiyon Kontrolcüsü (FR-07)

    Integral birikmesine karşı iki koruma (19 Kasım pist günü):
      - i_max: I teriminin direksiyona katkısı en fazla bu kadar olabilir (radyan).
        19 Kasım'da araç dururken (RB bırakılmış, karar düğümü hâlâ DRIVE) sabit
        -8 cm sapmayla I terimi 44 sn'de direksiyonu 0.13'ten 0.31'e taşıdı.
      - compute(..., integrate=False): araç gerçekten hareket etmiyorsa integral
        dondurulur (P ve D yine hesaplanır). Varsayılan True = eski davranış.

    Zikzaga karşı (24 Kasım pist, salınım 10 -> 24 cm büyüdü, direksiyon bir karede 0
    sonrakinde -0,3). Hepsinin varsayılanı eski davranış; değerler configs/autotrack.yaml'da:
      - hold_lost (s): şerit bir anlığına kaybolunca (çizgi sayısı 0) direksiyonu
        sıfırlamak yerine son komutu bu kadar süre tut. Eskiden tek karelik kayıpta
        çıkış 0'a düşüyor ve PID sıfırlanıyordu: direksiyon 0 <-> tam kırık atlıyordu.
      - d_jump (m): hata tek adımda bundan fazla atlarsa (şerit ölçümü zıpladı) o adımın
        türevi 0 sayılır. Gerçek araç 0,3 m/s'de 0,05 s'de en fazla ~2 cm kayar.
      - d_tau (s): türevi alçak geçiren süzgeçten geçir (gürültülü kareler direksiyonu
        sallamasın). 0 = süzgeç yok.
      - d_max (rad): türev teriminin direksiyona katkısı en fazla bu kadar.

    Tek çizgide yön tutma (6 Aralık pist, 16:35 kaydı 18,2-18,8 sn): sağa dönen ilk
    virajda direksiyon -0,15 iken çizgi sayısı 2 -> 1 düştü, şerit kodu yanlış çizgiyi
    alıp yanal ölçüm -0,16'dan -0,31'e zıpladı ve direksiyon +0,19'a (sola) döndü;
    0,4 sn sonra şerit kayboldu. Varsayılan kapalı:
      - tek_cizgi_tut (s): çizgi sayısı 1 iken yeni komut son komutun TERS yönündeyse
        (ve son komut en az tek_cizgi_min rad ise) son komut bu kadar süre tutulur.
        Aynı yöndeki komutlar ve 2 çizgi her zaman aynen geçer. 0 = kapalı.
      - tek_cizgi_min (rad): bundan küçük son komutlar tutulmaz (düzde küçük düzeltmeler).
    """
    def __init__(self, Kp=1.5, Ki=0.05, Kd=0.3, max_steering=0.34, filter_window=3,
                 i_max=0.1, hold_lost=0.0, d_jump=None, d_tau=0.0, d_max=None,
                 tek_cizgi_tut=0.0, tek_cizgi_min=0.10):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.max_steering = max_steering
        self.i_max = i_max
        self.hold_lost = hold_lost
        self.d_jump = d_jump
        self.d_tau = d_tau
        self.d_max = d_max
        self.tek_cizgi_tut = tek_cizgi_tut
        self.tek_cizgi_min = tek_cizgi_min
        self.tek_since = None

        self.integral = 0.0
        self.prev_error = 0.0
        self.last_time = None
        self.d_filtered = 0.0
        self.last_output = 0.0
        self.lost_since = None

        # Ani gürültü sıçramalarını engellemek için Median Filtre tamponu
        self.error_buffer = deque(maxlen=filter_window)

    def reset(self):
        """Çizgi kaybolduğunda veya pist dışına çıkıldığında durumu sıfırlar."""
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_time = None
        self.d_filtered = 0.0
        self.last_output = 0.0
        self.lost_since = None
        self.tek_since = None
        self.error_buffer.clear()

    @staticmethod
    def _num(v):
        """Ayar sayı değilse ya da sonsuzsa None (o özellik kapalı sayılır)."""
        try:
            v = float(v)
        except (TypeError, ValueError):
            return None
        return v if math.isfinite(v) else None

    def _derivative(self, filtered_error: float, dt: float) -> float:
        """Türev terimi: zıplama reddi, alçak geçiren süzgeç ve üst sınır."""
        step = filtered_error - self.prev_error
        jump = self._num(self.d_jump)
        if jump is not None and jump > 0 and abs(step) > jump:
            d_raw = 0.0                     # ölçüm zıpladı: bu adımın türevine güvenme
        else:
            d_raw = step / dt
        tau = self._num(self.d_tau)
        if tau is not None and tau > 0:
            self.d_filtered += (dt / (tau + dt)) * (d_raw - self.d_filtered)
        else:
            self.d_filtered = d_raw
        d_term = self.Kd * self.d_filtered
        cap = self._num(self.d_max)
        if cap is not None and cap >= 0:
            d_term = max(-cap, min(cap, d_term))
        return d_term

    def _get_filtered_error(self, raw_error: float) -> float:
        """Son k kare içinden ortanca (median) değeri seçerek filtkeleme yapar."""
        self.error_buffer.append(raw_error)
        sorted_buffer = sorted(self.error_buffer)
        n = len(sorted_buffer)
        return sorted_buffer[n // 2]

    def _clamp_integral(self) -> None:
        """I teriminin katkısını ±i_max ile sınırla (anti-windup)."""
        if self.i_max is None or not self.Ki:
            return
        try:
            limit = abs(float(self.i_max) / float(self.Ki))
        except (TypeError, ValueError, ZeroDivisionError):
            return
        if not math.isfinite(limit):
            return
        if self.integral > limit:
            self.integral = limit
        elif self.integral < -limit:
            self.integral = -limit

    def compute(self, error: float, cizgi_sayisi: int = 2, current_time: float = None,
                integrate: bool = True) -> float:
        if current_time is None:
            current_time = time.time()

        # cizgi_sayisi == 0 ise PID güncellenmez. hold_lost > 0 ise kısa kayıpta son
        # komut tutulur; süre dolunca (ya da hold_lost = 0 ise hemen) sıfırlanır.
        if cizgi_sayisi == 0 or error is None:
            hold = self._num(self.hold_lost)
            if hold and hold > 0 and self.last_time is not None:
                if self.lost_since is None:
                    self.lost_since = current_time
                if current_time - self.lost_since <= hold:
                    return self.last_output
            self.reset()
            return 0.0
        self.lost_since = None

        filtered_error = self._get_filtered_error(error)

        if self.last_time is None:
            dt = 0.05
            self.prev_error = filtered_error
        else:
            dt = current_time - self.last_time

        if dt <= 0.0:
            dt = 1e-4

        p_term = self.Kp * filtered_error

        added = filtered_error * dt if integrate else 0.0
        self.integral += added
        self._clamp_integral()
        i_term = self.Ki * self.integral

        d_term = self._derivative(filtered_error, dt)

        raw_output = -(p_term + i_term + d_term)

        if raw_output > self.max_steering:
            output = self.max_steering
            self.integral -= added
        elif raw_output < -self.max_steering:
            output = -self.max_steering
            self.integral -= added
        else:
            output = raw_output

        output = self._tek_cizgi(output, cizgi_sayisi, current_time)

        self.prev_error = filtered_error
        self.last_time = current_time
        self.last_output = output

        return output

    def _tek_cizgi(self, output: float, cizgi_sayisi: int, t: float) -> float:
        """tek_cizgi_tut açıksa: 1 çizgide son komutun tersine dönme, süre dolana kadar tut."""
        hold = self._num(self.tek_cizgi_tut)
        last = self.last_output
        min_cmd = self._num(self.tek_cizgi_min)
        if min_cmd is None:
            min_cmd = 0.0
        if (hold is None or hold <= 0 or cizgi_sayisi != 1 or self.last_time is None
                or abs(last) < min_cmd or output * last >= 0.0):
            self.tek_since = None
            return output
        if self.tek_since is None:
            self.tek_since = t
        if t - self.tek_since <= hold:
            return last
        return output
