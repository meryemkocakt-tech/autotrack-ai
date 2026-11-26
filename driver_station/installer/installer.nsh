; Windows kurulumu: "AutoTrack Driver Station kapatılamaz" hatası (26 Kasım)
; Sorumlu: Meryem Nur Kocak (WP7)
; electron-builder'ın kendi kontrolü uygulama kapalıyken bile bu hatayı verebiliyor
; (electron-builder #8131). Kurulumdan önce açık kalmış uygulama süreçleri kapatılır.
!macro customCheckAppRunning
  nsExec::Exec `taskkill /F /T /IM "${APP_EXECUTABLE_FILENAME}"`
  Pop $0
  Sleep 1000
!macroend
