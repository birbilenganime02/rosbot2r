# Deneyler — Boş Koridor Statik Harita Üretimi

- **Dünya:** `dunylar/koridor_0_slam.world` (insansız boş koridor)
- **Haritalama:** `tek_komut_slam.launch.py` + `otonom_devriye.py`
- **Kayıt:** `map_saver_cli -t /rtabmap/map` -> `haritalar/koridor_sabit_v2.pgm` & `haritalar/koridor_sabit_v2.yaml` (1213x266 @ 0.02 m/pix)
- **Sonraki adımlar:** `B0_baseline` ve `A1_adaptif` altında `1_kisi`, `4_kisi`, `8_kisi` koşuları eklenecek.
