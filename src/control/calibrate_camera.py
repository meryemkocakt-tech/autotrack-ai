import cv2
import numpy as np

def calculate_homography():
    """
    AutoTrack AI - Kuş Bakışı / Metre Kalibrasyonu (Homography)
    """
    # 1. Kameradan alınan karedeki A4 kağıdının 4 köşesi (piksel cinsinden)
    # Fotoğraf çekildiğinde bu koordinatlar resme bakılarak girilecek: [sol_üst, sağ_üst, sağ_alt, sol_alt]
    src_pts = np.float32([
        [200, 300],  # Sol üst piksel
        [440, 300],  # Sağ üst piksel
        [500, 420],  # Sağ alt piksel
        [140, 420]   # Sol alt piksel
    ])

    # 2. Gerçek dünyadaki A4 kağıdının metre cinsinden boyutları (21 cm x 29.7 cm)
    # X yönü: 0.21 metre, Y yönü: 0.297 metre
    real_width = 0.21   # metre
    real_height = 0.297 # metre

    dst_pts = np.float32([
        [0, 0],
        [real_width, 0],
        [real_width, real_height],
        [0, real_height]
    ])

    # 3. Piksel -> Metre Dönüşüm Matrisi (Homography Matrix)
    matrix, _ = cv2.findHomography(src_pts, dst_pts)

    print("--- Kalibrasyon Matrisi Başarıyla Hesaplandı ---")
    print(matrix)
    
    # 4. Örnek Sapma Dönüşümü Testi
    # Örneğin kamerada şerit ortasından 50 piksel sağda tespit ettik:
    px_error = np.array([[[320 + 50, 400]]], dtype=np.float32) # [x, y]
    real_pos = cv2.perspectiveTransform(px_error, matrix)
    
    print(f"\nÖrnek: +50 px sapma -> Gerçek Dünyada Yaklaşık {real_pos[0][0][0]:.3f} Metre Sapmaya denk geliyor.")

if __name__ == '__main__':
    calculate_homography()
