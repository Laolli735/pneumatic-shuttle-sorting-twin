PROGRAM PLC_PRG
VAR
    // Käyttötilat ja komennot (HMI -> PLC)
    bAutoMode       : BOOL := FALSE; // Kohta 2 & 9: Automaattiajo päälle/pois
    bEStop          : BOOL := FALSE; // Kohta 9: Hätäseis
    bCmdReset       : BOOL := FALSE; // Häiriön / Hätäseisin kuittaus
    bMaintMode      : BOOL := FALSE; // Kohta 10: Huoltotila (vain Huolto-käyttäjäryhmä)

    // Huoltotilan käsiajokomennot (Kohta 10)
    bManM1          : BOOL := FALSE;
    bManM2          : BOOL := FALSE;
    bManV11         : BOOL := FALSE;
    bManV12         : BOOL := FALSE;

    // Kenttäanturit
    bSensorA9       : BOOL := FALSE; // Kappale syötetty Kuljettimelle 2
    bSensorA7       : BOOL := FALSE; // Metallikappale -> Laatikko 2
    bSensorA5       : BOOL := FALSE; // Muovikappale pysäytys kelkalle
    bSensorA4       : BOOL := FALSE; // Paineilmakelkka saapunut Kuljettimelle 1
    bWorkpieceMetal : BOOL := FALSE; // Materiaalitunnistus (TRUE = Metalli, FALSE = Muovi)

    // Toimilaitteet (PLC -> Kenttä)
    bConveyor1_M1   : BOOL := FALSE; // Kuljetin 1 (Muovi -> Laatikko 1)
    bConveyor2_M2   : BOOL := FALSE; // Kuljetin 2 (Syöttö & Metalli -> Laatikko 2)
    bValveV11       : BOOL := FALSE; // Paineilmakelkka työntö Kuljettimelle 1
    bValveV12       : BOOL := FALSE; // Paineilmakelkka palautus Kuljettimelle 2

    // Tila- ja tuotantolaskurit (SCADA / Grafana)
    nSystemState    : INT := 0;      // 0=IDLE, 10=AUTO_RUN, 20=MANUAL_MAINT, 99=ESTOP_FAULT
    nStep           : INT := 0;      // Sekvenssivaihe (0..60)
    nTotalCount     : DINT := 0;
    nSortedACount   : DINT := 0;     // Laatikko 1 (Muoviset kappaleet)
    nSortedBCount   : DINT := 0;     // Laatikko 2 (Metalliset kappaleet)
END_VAR

// Kohta 9: Hätäseis pysäyttää kaiken välittömästi
IF bEStop THEN
    nSystemState  := 99;
    nStep         := 0;
    bAutoMode     := FALSE;
    bMaintMode    := FALSE;
    bConveyor1_M1 := FALSE;
    bConveyor2_M2 := FALSE;
    bValveV11     := FALSE;
    bValveV12     := FALSE;
ELSIF nSystemState = 99 THEN
    IF bCmdReset THEN
        nSystemState := 0;
        bCmdReset    := FALSE;
    END_IF;

// Kohta 10: Huoltotila (Huolto-käyttäjäryhmä ajaa kelkkaa ja hihnoja käsin)
ELSIF bMaintMode AND NOT bAutoMode THEN
    nSystemState  := 20;
    nStep         := 0;
    bConveyor1_M1 := bManM1;
    bConveyor2_M2 := bManM2;
    bValveV11     := bManV11 AND NOT bManV12;
    bValveV12     := bManV12 AND NOT bManV11;

// Kohta 2 & 9: Automaattiajo pois -> ajetaan alkutilaan ja pysäytetään
ELSIF NOT bAutoMode THEN
    nSystemState  := 0;
    nStep         := 0;
    bConveyor1_M1 := FALSE;
    bConveyor2_M2 := FALSE;
    bValveV11     := FALSE;
    bValveV12     := TRUE; // Palauta kelkka kotiasentoon (M2)

// Kohta 3–8: Automaattiajon sekvenssi
ELSE
    nSystemState := 10;
    CASE nStep OF
        0: // Alkutila: odotetaan kappaletta anturille A9
            bConveyor1_M1 := FALSE;
            bConveyor2_M2 := FALSE;
            bValveV11     := FALSE;
            bValveV12     := TRUE;
            IF bSensorA9 THEN
                nStep := 10;
            END_IF;

        10: // Kohta 3: Kuljetin 2 (M2) käynnistyy eteen (oikealle)
            bConveyor2_M2 := TRUE;
            bValveV12     := FALSE;
            IF bWorkpieceMetal AND bSensorA7 THEN
                // Kohta 4: Metallikappale saavutti anturin A7 -> Laatikko 2
                nStep := 20;
            ELSIF (NOT bWorkpieceMetal) AND bSensorA5 THEN
                // Kohta 5: Muovikappale saavutti anturin A5 -> pysäytä M2
                bConveyor2_M2 := FALSE;
                nStep := 30;
            END_IF;

        20: // Metallikappaleen syöttö Laatikkoon 2 ja M2 pysäytys
            bConveyor2_M2 := TRUE;
            IF NOT bSensorA7 THEN
                bConveyor2_M2 := FALSE;
                nSortedBCount := nSortedBCount + 1;
                nTotalCount   := nTotalCount + 1;
                nStep         := 0; // Kohta 8: Paluu alkutilaan
            END_IF;

        30: // Kohta 6: Muovikappale siirretään paineilmakelkalla (V11) Kuljettimelle 1
            bConveyor2_M2 := FALSE;
            bValveV11     := TRUE;
            bValveV12     := FALSE;
            IF bSensorA4 THEN
                // Kohta 7: Anturi A4 havainnut kelkan Kuljettimella 1
                bValveV11     := FALSE;
                bConveyor1_M1 := TRUE;
                nStep         := 40;
            END_IF;

        40: // Kohta 7: Kuljetin 1 siirtää muovikappaleen Laatikkoon 1 ja kelkka palautuu
            bConveyor1_M1 := TRUE;
            bValveV12     := TRUE;
            IF NOT bSensorA4 THEN
                bConveyor1_M1 := FALSE;
                bValveV12     := FALSE;
                nSortedACount := nSortedACount + 1;
                nTotalCount   := nTotalCount + 1;
                nStep         := 0; // Kohta 8: Paluu alkutilaan
            END_IF;
    END_CASE;
END_IF;
END_PROGRAM