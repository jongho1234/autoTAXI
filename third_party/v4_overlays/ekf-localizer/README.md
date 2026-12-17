# EKF Localizer 수정 패치

- 원본: [Autoware Core 1.9.0](https://github.com/autowarefoundation/autoware_core/tree/1.9.0) (commit `f25f83c632c1984ec276c894c41857d4abc0dad8`), `localization/autoware_ekf_localizer`
- 수정: `EKFLocalizer::timer_callback()`에서 새 측정값이 있는 주기에만 지연 게이트와 마할라노비스 게이트 진단을 추가합니다.
- 실행 파일: `runtime-libs/libautoware_ekf_localizer.so`

```bash
./scripts/run/build_ekf_localizer.sh            # 임시 폴더에 빌드하고 해시 비교
./scripts/run/build_ekf_localizer.sh /out/dir   # 결과를 지정한 폴더에 저장
```

원래 소스는 유실되어 배포 라이브러리와 원본 라이브러리의 기계어를 비교해 패치를 복원했습니다.
위 스크립트로 다시 빌드한 파일은 배포 라이브러리와 SHA-256이 같습니다. 패치의 주석 문구는 복원하면서 새로 썼습니다.
