# firmware

실물 OpenCR에 펌웨어를 올린다. 가상 OpenCR과 같은 vendored 소스(`exts/waffle.vopencr/native/vendor/`)에 같은 `waffle.patch`를 적용해 빌드하므로, 실물과 가상 보드가 같은 펌웨어를 돈다.

## 준비 (처음 한 번)

arduino-cli와 OpenCR 1.5.3 보드 패키지(`OpenCR:OpenCR:OpenCR`)가 필요하다.

## 올리기

bringup을 끄고, Arduino IDE 시리얼 모니터도 닫는다. 올리는 동안 서보 torque가 풀려 팔이 처진다.

```bash
firmware/flash.sh /dev/ttyACM0
```

다른 OpenCR 보드는 가속도 offset(ADC count, 1 count = 0.000599 m/s²)을 다시 재서 넣는다(`measure/README.md`):

```bash
IMU_ACC_BIAS="262 -144 1058" firmware/flash.sh /dev/ttyACM0
```

## 원본과 다른 점

| 변경 | 위치 |
| --- | --- |
| 서보 갱신 10 ms(원본 20), 전류·속도·위치를 sync read 한 번으로 | `waffle.patch` |
| 가속도 offset 보정(이 보드 값) | `waffle.patch`, `flash.sh`의 `IMU_ACC_BIAS` |
| 부팅 멜로디 끔, 12 V를 끌 때 저전압 경고음 끔 | `flash.sh`(실물만) |

vendored 소스가 바뀌지 않았는지 `VENDOR.sha256`으로 확인한 뒤 빌드한다.
