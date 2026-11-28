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
![Web-SCADA 3D Digital Twin_v2](docs/hmiv2.png)
![Huolto](docs/hmi-huolto.png)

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
---

## Uudet FAT-demo-ominaisuudet (vika- ja huoltosimulointi)

Web-SCADA-käyttöliittymää ja PLC-simulaattoria (`plc-simulator/sim_plc.py`) on laajennettu 14.12. FAT-demoa varten seuraavilla toiminnallisuuksilla:

1. **Jatkuva automaattisyöttö (`TOGGLE_AUTO_FEED` / `bAutoFeed`):**
   * Automaattiajossa (`AUTO_RUN`, tila `10`) linja syöttää metalli- ja muovikappaleita vuorotellen kuljettimelle M2, kun syöttöalue (`A9`) on vapaa ja linjalla on alle kolme kappaletta.
   * Automaattisyötön voi kytkeä päälle tai pois suoraan ohjauspaneelin **Automaattisyöttö: PÄÄLLÄ / POIS** -painikkeesta.

2. **Ylikokoisen kappaleen tunnistus ja tukoksen poisto (`FEED_OVERSIZED` / `CLEAR_JAM`):**
   * **+ Syötä Ylikokoinen (A9)** -painike syöttää linjalle ylikokoisen kappaleen (näkyy 3D-näkymässä suurena oranssina laatikkona).
   * Kun ylikokoinen kappale saavuttaa painekelkan suun (`x >= 0.85`), PLC pysäyttää linjan turvallisesti vikatilaan (`99`, `bOversizeJam = True`).
   * Tukoksen poistaminen (**Poista ylikokoinen kappale**) on sallittu vain **Huolto**-käyttäjäryhmälle (`MAINTENANCE`), minkä jälkeen linja palautetaan valmiustilaan **KUITTAUS** (`RESET`) -painikkeella.

3. **Painekelkan vikasimulointi ja korjaus (`SHUTTLE_FAULT` / `REPAIR_SHUTTLE`):**
   * **Simuloi kelkkavika** -painike asettaa painekelkan vikatilaan (`bShuttleFault = True`), pysäyttää linjan tilaan `99` ja muuttaa kelkan punaiseksi 3D-mallissa.
   * **Korjaa painekelkka** -painike on aktiivinen vain **Huolto**-roolissa ja kuittaa mekaanisen kelkkavian ennen linjan uudelleenkäynnistystä.

### Uudistettu Web-SCADA HMI -käyttöliittymä (FAT-demo)

#### Päänäkymä ja 3D-linjasimulointi (Operaattori)
![Web-SCADA HMI v2 – Päänäkymä ja 3D-visualisointi](docs/hmiv2.png)

#### Huoltonäkymä ja vianhallinta (Huolto-käyttäjäryhmä)
![Web-SCADA HMI – Huolto-käyttäjäryhmä ja viankorjaus](docs/hmi-huolto.png)
