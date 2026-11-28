# Paineilmakelkka-lajittelulinja — IIoT, Web-SCADA & 3D Digital Twin

Teollisuusautomaation lajittelulinjan kokonaisvaltainen simulointi- ja valvontajärjestelmä, joka yhdistää **IEC 61131-3 Structured Text (ST)** -logiikan, salatun **OPC UA** -tiedonsiirron (`Basic256Sha256`), **Three.js 3D Digital Twin** -käyttöliittymän, roolipohjaisen käyttöoikeuksien hallinnan (**RBAC**: Operaattori & Huolto) sekä **PostgreSQL + Grafana** -tuotantoanalytiikan.

## Järjestelmän toiminta ja laitteisto

* **Kuljetin 1 (`M1`):** Ylempi hihnakuljetin, joka siirtää muovikappaleet paineilmakelkalta **Laatikkoon 1**.
* **Kuljetin 2 (`M2`):** Alempi syöttö- ja lajittelukuljetin, joka kuljettaa metallikappaleet suoraan **Laatikkoon 2**.
* **Paineilmatoiminen kelkka (`V11` / `V12`):** Siirtää muovikappaleet Kuljettimelta 2 Kuljettimelle 1 (`V11`) ja palautuu kotiasentoon (`V12`).
* **Kenttäanturit:**
  * **`A9`:** Kappaleen syöttötunnistus Kuljettimelle 2.
  * **`A7`:** Metallikappaleen tunnistus $\rightarrow$ ohjaus Laatikkoon 2.
  * **`A5`:** Muovikappaleen pysäytys kelkan kohdalle Kuljettimella 2.
  * **`A4`:** Paineilmakelkan saapuminen Kuljettimelle 1.
* **Käyttötilat ja turvallisuus:**
  * **Automaattiajo (`AUTO`):** Täysautomaattinen lajittelusekvenssi (vaiheet 0–50) sekä linjan pysäytys alkutilaan.
  * **Hätäseis (`E-STOP`):** Pysäyttää välittömästi kuljettimet M1/M2 ja paineilmakelkan, kirjaa hälytyksen tietokantaan ja vaatii kuittauksen.
  * **Huoltotila (`MAINTENANCE`):** Lukittu **Huolto**-käyttäjäryhmälle; mahdollistaa kuljettimien M1 ja M2 sekä kelkkaventtiilien V11/V12 erillisen käsiajon.

## Käyttöliittymät

### Web-SCADA / HMI & 3D Digital Twin
![Web-SCADA 3D Digital Twin](docs/paineilmakelkka-lajittelulinja-scada-hmi.png)

### Grafana — OEE & Tuotantoanalytiikka
![Grafana OEE Dashboard](docs/paineilmakelkka-lajittelulinja-graafi.png)
![demovideo](https://github.com/Laolli735/pneumatic-shuttle-sorting-twin/raw/main/docs/vid2.mp4)
## Käynnistys (Docker Compose)


```bash
docker compose up -d --build
Web-SCADA & 3D Digital Twin: http://localhost:8000

Grafana OEE Dashboard: http://localhost:3000/d/sorting-line-oee (tunnukset: admin / admin)

OPC UA PLC Simulator: opc.tcp://localhost:4841
---

## Demovideo (3D Digital Twin)

Korjattu kaksoiskuljetin- ja paineilmakelkkasekvenssi — muovikappale pysähtyy anturille A5, siirtyy kelkalla V11/A4 Kuljettimelle 1 (M1) ja kulkee ylempää hihnaa pitkin suoraan Laatikkoon 1:

https://github.com/Laolli735/pneumatic-shuttle-sorting-twin/raw/main/docs/vid2.mp4

*(Aiempi kehitysversio ennen Kuljettimen 1 loppukuljetuksen vaiheistusta: [docs/vid.mp4](docs/vid.mp4))*
