@echo off
rem Driver Station'i terminale komut yazmadan acar (Windows).
rem Masaustune kisayol: bu dosyaya sag tik > Gonder > Masaustu (kisayol olustur).
rem Kurulum dosyasi (.exe) kullaniliyorsa buna gerek yok.
cd /d "%~dp0"
if not exist node_modules\electron\dist\electron.exe (
  echo Ilk acilis: paketler kuruluyor, 1-2 dakika surebilir...
  call npm install
  call node node_modules\electron\install.js
)
start "" node_modules\electron\dist\electron.exe .
