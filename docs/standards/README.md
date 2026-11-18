# Standards used by ACC v2 (local copies, not in Git)

The PDF files and their text extractions (`*.txt`, made with MATLAB `extractFileText`) are
kept out of Git (`.gitignore`): they are third-party documents that can be downloaded again.
After downloading, check the SHA-256 to be sure the local copy is the one the requirements
were checked against:

```powershell
Get-FileHash docs\standards\<file>.pdf -Algorithm SHA256
```

| Ref. | Local file | Document | Version / edition | Date | Official URL | Size (bytes) | SHA-256 |
|---|---|---|---|---|---|---|---|
| S3 | `UN_R152_OJ_L_2024_2497.pdf` | UN Regulation No 152 – Uniform provisions concerning the approval of motor vehicles with regard to the Advanced Emergency Braking System (AEBS) for M1 and N1 vehicles | Consolidated text up to Supplement 3 to the 02 series of amendments (entry into force 24 September 2023). EU Official Journal L 2024/2497 | Published 27 September 2024; downloaded 2026-11-05 (manually, browser) | https://eur-lex.europa.eu/eli/reg/2024/2497/oj/eng | 2 005 925 | `2734DB5874950924194DD0AC745AADD9392CC007BBC9406B7B89B3CE36186588` |
| S4 | `EuroNCAP_SD_Vehicle_Assistance_v1.2.pdf` | Euro NCAP – Safe Driving – Vehicle Assistance Protocol | v1.2 (page footers "Version 1.2 — July 2026"; the cover also prints "Version 1.1.0 — July 2026"). Implementation January 2026 | July 2026; downloaded 2026-10-23 | https://cdn.euroncap.com/cars/assets/Euro_NCAP_Protocol_Safe_Driving_Vehicle_Assistance_v1_2_b6fb486fa6.pdf | 1 314 675 | `196583CE2EEE0516B0F259413FD1B1937EC5D539FFB23FCD80B7604A11C8ED2A` |
| D1 | `Continental_ARS408-21_datasheet.pdf` | Continental ARS 408-21 Long Range Radar Sensor 77 GHz – Data Sheet (3 pages) | Print ID 091018_FS_ARS_408_21_EN_HS (white-label copy distributed by AutonomouStuff) | Downloaded 2026-11-17 | https://platformselect.autonomoustuff.com/wp-content/uploads/2020/08/ARS-408-21-whitelabel.pdf | 1 074 507 | `DCAAA468BDCF7B5DDB7F313033F5284A6376EE1B3E92106A63EF67A2DEC38273` |

Notes:

- **UN R152:** the EUR-Lex text is a documentation copy; only the UNECE original texts have
  legal effect (status document TRANS/WP.29/343). EUR-Lex blocks scripted downloads (HTTP 202
  bot check), so download the PDF in a browser (PDF button on the page above).
- **Euro NCAP:** v1.2 is the reference for this project. v1.1 (October 2025,
  `https://www.euroncap.com/media/91705/euro-ncap-protocol-safe-driving-vehicle-assistance-v11.pdf`)
  is no longer available (HTTP 404 on 2026-10-23) and is not used. Copyright © Euro NCAP 2026:
  "Permission is granted for this material to be shared for non-commercial, educational
  purposes, provided that this copyright statement appears on the reproduced materials and
  notice is given that the copying is by permission of Euro NCAP."
- **ARS 408-21 data sheet (D1):** product data sheet, used for the radar model parameters of
  Stage 11b (`simulink/radar_params.m`, `docs/radar_model.md`). The data sheet table gives the
  cycle time as "app. 72 ms" while the text of page 1 says "17 / sec" (≈ 59 ms); the table value
  (72 ms, slower = conservative) is used. A newer copy exists on the Aumovio site
  (`121118_FS_ARS-408-21_EN_HS.pdf`); it could not be downloaded here (TLS certificate error).
- **Not available for free** (no local copy): ISO 15622:2018 (S1), ISO 26262:2018 (S5),
  ISO 21448:2022 (S6), ISO/SAE 21434:2021 (S7), MISRA C (S9). See the source register in
  `docs/requirements_v2.md` §1.
