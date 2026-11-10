import time
from collections import deque

class PIDController:
    """
    AutoTrack AI - Yanal Hata için Filtreli PID Direksiyon Kontrolcüsü (FR-07)
    """
    def __init__(self, Kp=0.0015, Ki=0.00005, Kd=0.0003, max_steering=0.34, filter_window=3):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.max_steering = max_steering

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

    def compute(self, error: float, cizgi_sayisi: int = 2, current_time: float = None) -> float:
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

        self.integral += filtered_error * dt
        i_term = self.Ki * self.integral

        d_error = (filtered_error - self.prev_error) / dt
        d_term = self.Kd * d_error

        raw_output = -(p_term + i_term + d_term)

        if raw_output > self.max_steering:
            output = self.max_steering
            self.integral -= filtered_error * dt
        elif raw_output < -self.max_steering:
            output = -self.max_steering
            self.integral -= filtered_error * dt
        else:
            output = raw_output

        self.prev_error = filtered_error
        self.last_time = current_time

        return output
