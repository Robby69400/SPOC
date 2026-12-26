@echo off
cls
del .\compiled-firmware\*.bin
docker build -t uvk5 .
docker run --rm -v %CD%\compiled-firmware:/app/compiled-firmware uvk5 /bin/bash -c "cd /app && make clean && make -s ENABLE_EEPROM_512K=0 ENABLE_FULL_BAND=1 TARGET=SPOC_K5V1_1.0.0_8k && cp *packed.bin compiled-firmware/"

time /t
pause