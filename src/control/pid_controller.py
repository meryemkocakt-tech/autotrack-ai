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
    """
    def __init__(self, Kp=1.5, Ki=0.05, Kd=0.3, max_steering=0.34, filter_window=3,
                 i_max=0.1):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.max_steering = max_steering
        self.i_max = i_max

        self.integral = 0.0
        self.prev_error = 0.0
        self.last_time = None

        # Ani gürültü sıçramalarını engellemek için Median Filtre tamponu
        self.error_buffer = deque(maxlen=filter_window)

    def reset(self):
        """Çizgi kaybolduğunda veya pist dışına çıkıldığında durumu sıfırlar."""
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_time = None
        self.error_buffer.clear()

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
        # cizgi_sayisi == 0 ise PID güncellenmez, sıfırlanır
        if cizgi_sayisi == 0 or error is None:
            self.reset()
            return 0.0

        filtered_error = self._get_filtered_error(error)

        if current_time is None:
            current_time = time.time()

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

        d_error = (filtered_error - self.prev_error) / dt
        d_term = self.Kd * d_error

        raw_output = -(p_term + i_term + d_term)

        if raw_output > self.max_steering:
            output = self.max_steering
            self.integral -= added
        elif raw_output < -self.max_steering:
            output = -self.max_steering
            self.integral -= added
        else:
            output = raw_output

        self.prev_error = filtered_error
        self.last_time = current_time

        return output
