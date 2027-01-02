# SmartThermal — Documento di progetto

> Stato: **0.2.5** (§24: regime dell'acqua, previsioni più stabili; §23, 0.2.4: fine dell'impulso "scalda termosifoni"; §22, 0.2.3: fine della
> finestra aperta; §21, 0.2.2: finestra rilevata prima; §20, 0.2.1: due modi per finire la pre-accensione, campo supportato da 10 h e
> controllo della sonda della stanza; §19, 0.2.0: regolazione
> rivista dopo la prima prova su un impianto, livelli al posto delle temperature; la 0.1.0 è
> la prima versione pubblicata). Le sigle **v0.1** e **v0.2** nel
> documento indicano le fasi di sviluppo interne (primo e terzo giro di progettazione), non
> versioni pubblicate: la 0.1.0 le contiene entrambe. Contiene il primo giro, il secondo giro
> di progettazione (apprendimento con casa vuota §4.4 e §5.6, export portabile §12, impulso
> "scalda termosifoni" §9.6) e il terzo giro: sonde di mandata e ritorno (§3, §4.3, §9.6),
> stanze veloci e stima congiunta di `k`, `P`, `τ_rad` (§5), livelli senza pre-accensione
> (§7), formato binario 2 (§12), job CI su Linux (§15); infine, chiesti dal programma
> principale: temperatura al rientro da vacanza e assenza (§8), indicazioni sull'ingresso
> della temperatura e ingresso `heat_blocked` (§3).
> Le sezioni descrivono lo stato attuale; la §17 riassume le variazioni rispetto al progetto
> approvato, la §18 conserva la discussione e le misure del terzo giro. I punti ancora aperti
> sono in §16.

---

## 0. Scopo

Libreria C++ (Arduino + ESP-IDF + PlatformIO, un solo repository) che modella una stanza
riscaldata da termosifoni con comando on/off e decide, minuto per minuto, se chiedere
calore (`1`) o no (`0`), con tre obiettivi:

1. **Pre-accensione ottimale**: all'ora di inizio di una fascia la stanza deve essere a
   `T_set − 0,5 °C` (margine configurabile), tenendo conto di quanto velocemente la
   stanza si raffredda, del salto termico e della temperatura esterna.
2. **Spegnimento anticipato**: spegnere prima che l'inerzia dei termosifoni porti la
   stanza oltre il setpoint.
3. **Autoapprendimento** continuo e pesato per affidabilità, che si adatta alla stagione.

**Principio guida.** La libreria è un termostato programmabile che impara: lo scopo è
trovare la casa calda all'ora impostata, non tenere una stanza al decimo di grado. I
parametri appresi servono a decidere quando accendere e quando spegnere, non sono una
misura da laboratorio: la loro precisione conta solo finché migliora l'arrivo. Tutto deve
funzionare con la sola sonda della stanza (e, se c'è, quella esterna): le sonde di mandata e
ritorno sono un aiuto facoltativo, mai un requisito. Criteri e test si giudicano su questo
(§5.7, §15).

**Nei casi dubbi la caldaia resta spenta.** Quando le misure non bastano a decidere (finestra
forse ancora aperta, risalita incerta) si sceglie di non scaldare: qualche minuto di ritardo
costa meno che scaldare a finestra aperta. Fanno eccezione le protezioni (antigelo) e ciò che
l'utente chiede esplicitamente (accensione forzata, impulso).

Non-obiettivi: pilotare I/O, leggere sensori, gestire NTP, scrivere su EEPROM/NVS.
Tutto questo resta al programma che usa la libreria.

---

## 1. Identità del pacchetto

| Elemento | Valore |
| :--- | :--- |
| Repo GitHub | `https://github.com/FMazz97/SmartThermal` |
| `library.properties` `name`, classe facade, header facade | `SmartThermal`, `src/SmartThermal.h` |
| Cartella locale, componente ESP-IDF, `library.json` `name` | `smart_thermal` |
| Registry | `fmazz97/smart_thermal` (ESP Component Registry e PlatformIO) |
| Classi core | `smart_thermal_room` (`src/core/smart_thermal_room.h/.cpp`), `smart_thermal_schedule` (`src/core/smart_thermal_schedule.h/.cpp`) |
| Prefisso macro/tipi/costanti | `SMART_THERMAL_` |
| Autore / maintainer | FMazz97 |
| Licenza | MIT, Copyright (c) 2026 FMazz97 |
| Versione iniziale | `0.1.0` (allineata nei tre manifest) |
| IDF | `>=5.0` |
| Target | AVR (Mega 2560), ESP8266, ESP32 Arduino, ESP-IDF nativo, host nativo (solo test) |
| Descrizione | *Predictive room heating controller for on/off radiator systems: weekly schedule, self-learning thermal model, optimal preheat start and early stop against radiator overshoot.* |

Manifest, esclusioni, script `check_versions.py`, `.githooks`, workflow GitHub e
convenzione dei nomi degli esempi (`Arduino_Xxx`, `ESP-IDF_xxx`) ricalcano `../cs123x`.

### 1.1 Layout

```text
smart_thermal/
├── CMakeLists.txt            ← SRCS src/core/*.cpp, INCLUDE_DIRS src/core, nessun REQUIRES
├── idf_component.yml
├── library.properties
├── library.json              ← build.flags: -I src/core
├── keywords.txt
├── LICENSE, README.md
├── docs/design.md            ← questo documento
├── src/
│   ├── SmartThermal.h        ← facade Arduino camelCase (solo inoltro)
│   └── core/
│       ├── smart_thermal_types.h      ← tipi, enum, costanti condivisi
│       ├── smart_thermal_util.h/.cpp  ← CRC, arrotondamenti, default, helper di tempo/ingressi
│       ├── smart_thermal_schedule.h/.cpp
│       ├── smart_thermal_text.cpp     ← formato testuale del programma (escludibile)
│       ├── smart_thermal_room.h/.cpp  ← ciclo di update, linea temporale, decisione, API,
│       │                                 impulso termosifoni
│       ├── smart_thermal_room_text.cpp← formato testuale del modello appreso (escludibile)
│       ├── smart_thermal_binary.cpp   ← export binario portabile di programma e modello
│       ├── smart_thermal_model.cpp    ← osservatore e simulazione
│       └── smart_thermal_learn.cpp    ← apprendimento, finestra, anomalie
├── examples/
│   ├── SimulatedRoom/        (Arduino, stanza simulata: gira senza hardware)
│   ├── ScheduleText/         (Arduino, editor testuale del programma da seriale)
│   ├── Benchmark/            (Arduino, tempi e memoria sulla scheda, scenario in bench_sim.h)
│   ├── simulated_room/       (ESP-IDF)
│   ├── schedule_text/        (ESP-IDF)
│   └── benchmark_idf/        (ESP-IDF; non "benchmark": su Windows coinciderebbe con Benchmark/)
├── test/native/              ← test su PC e riferimento del benchmark — escluso dai pacchetti
└── scripts/                  ← check_versions.py, serial_csv_logger.py (logger CSV da seriale),
                              avr_z_clobber_check.py (indagine §16 punto 6)
    .githooks/, .gitattributes
    .github/workflows/        ← check-versions.yml, native-tests.yml (core e test su Linux)
```

### 1.2 Deviazioni concordate dalla skill dual-framework

- **Nessuna HAL** (`src/hal/` assente): tempo, sensori e uscita sono iniettati dal chiamante.
- Selezione piattaforma nel core: `ARDUINO` → `ESP_PLATFORM` → `SMART_THERMAL_NATIVE`
  (build host per i test) → altrimenti `#error`. Il core non include `<Arduino.h>` né
  header IDF: è C++ puro, il controllo serve solo a fallire esplicitamente su
  piattaforme non previste.

### 1.3 Convenzioni di codice

- `<stdint.h>`, `<math.h>`, `<string.h>` (non `<cstdint>`, `<cmath>`).
- Tipi a larghezza fissa ovunque (`int` su AVR è 16 bit).
- **Cast espliciti in stile C++**: `static_cast<float>(val)`, `static_cast<int16_t>(...)`.
  Nessuna conversione implicita int↔float nei calcoli.
- Letterali float con suffisso `f` (`0.5f`), funzioni float (`expf`, `logf`, `powf`, `fabsf`).
- Niente `enum class`: enum semplici con prefisso `SMART_THERMAL_`.
- Niente allocazione dinamica, niente virtual, niente template, niente eccezioni.
- Confronti temporali sicuri rispetto al wrap: `static_cast<int32_t>(a - b)`.

---

## 2. Tempo: struttura dedicata

Le epoche differiscono tra framework (avr-libc usa il 2000-01-01, newlib/ESP-IDF il 1970,
`time_t` a 32 o 64 bit). La libreria **non usa mai** un'epoca assoluta: usa solo
**differenze** di secondi e l'ora locale già scomposta.

```cpp
typedef struct {
    uint32_t mono_s;         // secondi che avanzano in modo continuo (UTC da NTP o TimeLib now()):
                             // si usano solo differenze, epoca qualsiasi
    uint16_t minute_of_day;  // ora locale 0..1439 (fuso + ora legale già applicati)
    uint8_t  dow;            // giorno locale: 0 = lunedì … 6 = domenica
    uint8_t  flags;          // SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK
} SMART_THERMAL_Time;

// Helper (nessuna dipendenza da <time.h>):
SMART_THERMAL_Time smart_thermal_make_time(uint32_t mono_s, uint8_t wday_sunday0,
                                           uint8_t hour, uint8_t minute);
```

`wday_sunday0` accetta la convenzione `tm_wday` (0 = domenica). Gli utenti di TimeLib, che
usa `weekday()` 1 = domenica, passano `weekday() - 1`.

### 2.1 Solo secondi, senza `millis()`: analisi dei rischi

Decisione: **bastano i secondi** dell'orologio sincronizzato. Non serve `millis()`.

| Rischio | Entità | Mitigazione |
| :--- | :--- | :--- |
| Risoluzione di 1 s su campioni da 60 s | ≤ 1,7 % su un singolo `dt` | Le stime usano finestre di molti minuti |
| Correzione NTP ogni 10 min | Con quarzo da 16 MHz: < 0,1 s. Anche con un risonatore allo 0,5 %: ≈ 3 s | Un salto < 120 s viene assorbito: `dt` reale usato nell'integrazione |
| Salto grande o all'indietro (primo sync, ora legale applicata a `mono_s`, reset) | Ore | **Discontinuità**: se `dt < 0` o `dt > 15 min`, reset delle finestre di stima, nessun apprendimento a cavallo, il modello integra con `dt` limitato |
| Nessun sync dopo il boot | `LOCAL_OK` assente | Fisica attiva (se `MONO_OK`), programma sconosciuto: vedi §10 |

Si raccomanda (non si impone) di passare in `mono_s` l'UTC e non l'ora locale, così il
cambio dell'ora legale non produce una discontinuità.

---

## 3. Ingressi e uscita

```cpp
typedef struct {
    SMART_THERMAL_Time time;
    float   t_room;          // °C, NAN se non valida
    float   t_ext;           // °C, NAN se non disponibile
    int8_t  heat_actual;     // stato reale del riscaldamento: 1/0, oppure -1 = sconosciuto
    float   t_flow;          // mandata misurata al collettore °C, NAN = n.d.
    float   heat_power_w;    // potenza idraulica misurata W (mandata, ritorno, portata), NAN = n.d.
    float   t_return;        // ritorno misurato al collettore °C, NAN = n.d.
    int8_t  heat_blocked;    // 1 = caldaia bloccata (acqua sanitaria...), 0 = no, -1 = sconosciuto
} SMART_THERMAL_Inputs;
// smart_thermal_make_inputs(time, t_room, t_ext) imposta i campi opzionali a "non disponibile".

uint8_t smart_thermal_room::update(const SMART_THERMAL_Inputs& in);   // 1 = ON, 0 = OFF
```

- La chiamata è prevista **ogni 60 s**, ma è tollerante a intervalli irregolari.
- **Temperatura della stanza**: va passata la lettura del minuto, senza medie lunghe. Il
  filtro contro il rumore è già l'osservatore (§4.3): una media in più aggiunge ritardo, che
  la libreria impara come ritardo della caldaia e come potenza, e la casa arriva fredda. Il
  programma deve solo scartare i valori sbagliati (per il DS18B20: 85 °C all'accensione,
  −127 °C scollegato, salti impossibili) e passare `NAN` quando nel minuto non ha una lettura
  valida, invece di ripetere l'ultima: con `NAN` la libreria sa che il dato manca, con un
  valore fermo imparerebbe da una temperatura falsa. Un `NAN` isolato non ha effetti: alla
  lettura successiva osservatore e apprendimento integrano anche i minuti saltati; `FAULT`
  scatta dopo 3 min (§10). Misure (test nativo, sonda letta ogni 30 s, casa di riferimento,
  mediana di 8 semi):

  | Ingresso | Arrivo medio / max | `P` (vero 3,2) | `L` (vero 3) |
  | :--- | :--- | :--- | :--- |
  | ultima lettura | 0,11 / 0,32 °C | 3,23 | 4,3 min |
  | media delle 2 letture del minuto | 0,09 / 0,29 °C | 3,31 | 4,9 min |
  | media di 10 letture (5 min) | **0,42 / 0,74 °C** | **3,96** | **7,5 min** |
  | ultima lettura, `NAN` isolati | 0,13 / 0,28 °C | 3,24 | 4,2 min |

  La media di 5 minuti esce dai criteri di §5.7; le altre tre li rispettano.
- **Fonte di calore bloccata** `heat_blocked`: `1` = la caldaia in questo minuto non dà
  calore ai termosifoni anche se il comando è ON (priorità all'acqua sanitaria, blocco della
  caldaia, qualunque motivo), `0` = no, `-1` = sconosciuto (default di
  `smart_thermal_make_inputs`). Vale in qualunque momento, all'avvio del comando o a metà di
  un'accensione. Serve **solo a non scambiare il blocco per un'anomalia**: nei minuti
  bloccati e nel transitorio che segue (con le sonde e la mandata a regime appresa: finché la
  mandata non torna entro 5 °C da `Tf_reg`, la stessa soglia che riconosce l'acqua sanitaria,
  al massimo 30 min; altrimenti 10 min):
  - niente rilevamento di anomalie e di finestra aperta (la stanza che rallenta è spiegata),
    quindi niente sospensione dell'apprendimento di 60–120 min;
  - con le sonde, campioni di mandata e ritorno a regime e taratura di "termosifoni caldi"
    scartati.

  L'apprendimento di `k`, `P`, `τ_rad` e `L` non cambia, e nemmeno osservatore, previsione e
  uscita. Escludere anche quei dati è stato provato e peggiora (mediana di 8 semi, casa di
  riferimento con acqua sanitaria all'avvio nel 20 % delle accensioni e a metà accensione):
  togliendo i campioni di `L`, `L` torna al vero (3,2 min invece di 4,4) ma la pre-accensione
  non copre più i ritardi dell'acqua sanitaria, che sono reali, e l'arrivo massimo sale da
  0,46 a 0,55 °C (con le sonde da 0,38 a 0,77, fuori dai criteri); tenendo `L` ma togliendo i
  dati per `k`, `P`, `τ_rad`, i parametri peggiorano (`1/k` 19,1 h, `τ_rad` 30 min). Con la
  sola esclusione delle anomalie la casa di riferimento resta identica (lì l'acqua sanitaria
  non ne provoca) e in una stanza da 5 h senza sonde i minuti di anomalia si dimezzano
  (3395 → 1558). Senza questo ingresso tutto resta come oggi: i ritardi dell'acqua sanitaria
  finiscono nella dispersione di `L` e, con le sonde, nella carica misurata.

  **Indicazione d'uso**: facoltativo, default `-1`. Va passato solo se il programma lo
  conosce già: nelle stanze normali i risultati sono identici con e senza; aiuta le stanze
  veloci senza sonde. Non vale la pena aggiungere hardware solo per ricavarlo.
- `heat_actual` predispone il multi-zona (§13). Con `-1` la stanza assume che il
  riscaldamento segua la propria uscita. Quando un altro termostato (es. il bagno) accende
  i termosifoni e lo si sa, il modello usa il dato reale per l'apprendimento.
- **Sonde di mandata e ritorno** (`t_flow`, `t_return`, facoltative, misurate al
  collettore; valide tra 0 e 95 °C). Senza sonde la libreria funziona come senza; con le
  sonde:
  - impara la **mandata e il ritorno a regime** (`Tf_reg`, `Tr_reg`, §5.1);
  - **misura il ritardo `L`** dalla salita della mandata (§5.1);
  - **misura la carica dei termosifoni** dalla temperatura dell'acqua, seconda misura
    dell'osservatore (§4.3). Copre anche la priorità all'acqua sanitaria a metà di
    un'accensione: l'acqua si raffredda e la carica misurata scende;
  - ferma l'impulso "scalda termosifoni" sul ritorno e tara la carica "termosifoni caldi"
    (§9.6);
  - la mandata a regime sostituisce `t_flow_c` nella correzione EN 442 (§4.1). La lettura
    istantanea non si usa mai per prevedere il futuro: a pompa ferma è acqua ferma nei tubi.

  Si assume che la pompa del circuito giri quando il riscaldamento è realmente acceso.
- **Potenza misurata** `heat_power_w`: ricava lo stato reale del riscaldamento quando
  `heat_actual` è sconosciuto (`potenza > heat_power_on_w`, default 100 W) ed è esposta in
  diagnostica. Non entra nel modello: è il calore messo nell'acqua in centrale, non quello
  ceduto alla stanza, e va a zero a pompa ferma mentre i termosifoni cedono ancora (§18.4).

---

## 4. Modello termico

### 4.1 Stati e equazioni

Tre stati, uno misurato e due stimati:

| Stato | Significato |
| :--- | :--- |
| `T` | temperatura della stanza (misurata) |
| `h ∈ [0,1]` | "carica" virtuale dei termosifoni: 0 = freddi, 1 = a regime |
| `q` [°C/h] | apporti interni non modellati: cucina, persone, sole (≥ 0 tipicamente) |

```text
u_eff(t) = u(t − L)                       (ritardo all'accensione; allo spegnimento immediato)
dh/dt    = (u_eff − h) / τ_rad
dT/dt    = −k·(T − T_ext) + P·h·φ(T) + q
φ(T)     = ((T_w − T) / (T_w − 20))^1.3          (EN 442; φ ≡ 1 se T_w < 30 → disabilitato)
T_w      = (Tf_reg + Tr_reg) / 2 se appresi con le sonde, altrimenti t_flow_c
```

| Parametro | Unità | Default (casa poco isolata) | Limiti di plausibilità |
| :--- | :--- | :--- | :--- |
| `k` (dispersione; `1/k` = costante di tempo della casa) | 1/h | 1/25 | `1/k` ∈ [2, 200] h |
| `P` (potenza dei termosifoni sulla stanza) | °C/h | 2,0 | [0,3 ; 20] |
| `τ_rad` (inerzia dei termosifoni) | min | 25 | [3 ; 120] |
| `L` (ritardo caldaia: accensione, priorità acqua sanitaria) | min | 5 (media) + dispersione | [0 ; 30] |
| `t_flow_c` (mandata nominale, **opzionale**) | °C | 0 = disabilitato | 0 oppure [35 ; 85] |
| `Tf_reg`, `Tr_reg` (mandata e ritorno a regime, solo con le sonde) | °C | ignoti | [20 ; 95] |

La temperatura dell'acqua è facoltativa perché non tutti possono leggerla. Senza sonde e
con `t_flow_c` = 0, `φ ≡ 1` e `P` resta costante: il modello funziona comunque, solo con
una cessione un po' meno precisa al variare della temperatura della stanza.
Esempio con la mandata impostata a 60 °C: senza sonde il valore lo passa
il programma principale in `t_flow_c`; con le sonde la libreria impara da sola l'acqua a
regime.

`1/k` minimo 2 h e `P` massimo 20 °C/h coprono anche le stanze con poca inerzia (cappotto
interno, mansarde): una stanza da 2 h con 23 °C di differenza dall'esterno richiede
`P` ≈ 12–16 °C/h. Sotto 2 h è più probabile una sonda vicina a un termosifone (§18.8).
Costanti `SMART_THERMAL_HOUSE_TAU_MIN_H` e `SMART_THERMAL_POWER_MAX_C_H`.

### 4.2 Calore residuo e riaccensioni ravvicinate

`h` è uno stato continuo, quindi una riaccensione ravvicinata parte da `h > 0`:

- i termosifoni sono ancora caldi, perciò la stanza riprende a salire prima;
- la pre-accensione calcolata da quello stato è più corta;
- l'overshoot previsto all'OFF parte dal valore reale di `h`, non da 1.

Il fattore `φ(T)` rende la cessione di calore dipendente dalla temperatura ambiente:
con la stanza più calda il termosifone cede meno.

`h` non viene solo simulato in anello aperto: viene **corretto dall'osservatore** (§4.3)
confrontando la pendenza misurata con quella prevista.

### 4.3 Osservatore (filtro di Kalman a 3 stati)

Stato `[T, h, q]`, misura `T`, con parametri `k, P, τ_rad, L` presi dal modello appreso.
Distinguere `h` da `q` è possibile perché hanno dinamiche diverse:

- `h` è legato al comando: cresce dopo ON + `L` e decade con `τ_rad` dopo OFF;
- `q` è un disturbo lento a passeggiata casuale, con varianza di processo bassa.

Un eccesso di pendenza poco dopo l'OFF viene quindi attribuito a `h`. Un eccesso a
termosifoni freddi da ore viene attribuito a `q` (cucina, persone, sole).

**Seconda misura con le sonde** (§3): con la pompa in moto da almeno 2 min, la media di
mandata e ritorno approssima l'acqua nei termosifoni e dà la carica misurata

```text
T_m = (T_flow + T_ret)/2,   T_m_reg = (Tf_reg + Tr_reg)/2
h_mis = clamp(((T_m − T) / (T_m_reg − T))^1.3, 0, 1)
```

(EN 442: la potenza ceduta dipende solo da acqua − stanza; superficie e modello del
termosifone sono una costante che sta in `P`). `h_mis` entra come aggiornamento scalare
sequenziale (rumore 0,08), mai come sovrascrittura di `h`. Non si usa durante il
transitorio d'avvio (`mandata − ritorno` oltre 1,5 volte la differenza di regime + 2 °C):
l'acqua calda sta ancora attraversando i termosifoni e la media al collettore li
sopravvaluta. A pompa ferma nessuna misura: l'ultima fissa la carica allo spegnimento, poi
`h` cala con `τ_rad`. Valvole termostatiche che chiudono falsano `h_mis` (consiglio: tutte
aperte, o sopra il setpoint, nella stanza governata).

Costo stimato: circa 100 operazioni float a ogni `update`, più una `powf` con le sonde.

### 4.4 Profilo orario degli apporti interni

`q` viene anche appreso come **profilo orario dei giorni feriali**: 24 celle `int8_t`,
aggiornate con media mobile esponenziale solo con dati affidabili. Esempio: alle 19–21
si cucina, quindi `q > 0`; alle 5–7 `q ≈ 0`, scaldano solo i termosifoni.

Feriali e festivi sono trattati in modo diverso:

| Tipo di giorno | Apprendimento del profilo | Peso del profilo nelle predizioni |
| :--- | :--- | :--- |
| **Feriale** (maschera configurabile, default lun–ven) | sì | 0,5 (prudente) |
| **Festivo** (gli altri giorni) | no: giornate poco ripetibili (fuori casa o in casa) | 0: solo il `q̂` attuale, che decade verso 0 |
| Qualunque giorno con vacanza o "giornata fuori" attiva | no (casa vuota, falserebbe il profilo); in compenso i dati notturni pesano di più per il modello (§5.6) | 0 |

Il profilo si aggiorna solo quando `k` e `τ_rad` sono affidabili (confidenza ≥ 80 % e
≥ 50 %): prima imparerebbe l'errore del modello sul raffreddamento (nelle stanze veloci
valori negativi dopo ogni calo di setpoint), escludendo proprio quelle ore dalla stima di
`k` e `τ_rad`.

Nella predizione il `q̂` attuale stimato dall'osservatore decade verso il profilo
pesato (o verso 0) con una costante di circa 1 h. Un apporto previsto ma assente può
solo far arrivare un po' più freddi, mai in ritardo di molto: il peso 0,5 lo limita.

### 4.5 Predizione

Integrazione in avanti a passo variabile (2 min vicino, 5 min lontano). Per `h` si usa
l'aggiornamento esponenziale esatto, stabile per qualunque passo. Orizzonte massimo 24 h
(≈ 300 passi).

Funzioni interne:

- `predict_time_to_reach(target, u=1)` → minuti per arrivare a `target` accendendo ora;
- `predict_peak(u=0)` → picco e istante del picco spegnendo ora;
- `predict_T_at(t, u=0)` → temperatura a un istante futuro restando spenti.

Gli apporti `q` entrano nelle previsioni come **media degli ultimi 10 minuti** (0.2.5): un solo
passo della sonda (0,0625 °C) sposta `q` di circa 0,1 °C/h, e una previsione di un'ora e mezza lo
trasforma in più di 0,1 °C, quanto basta ad accendere e spegnere. Osservatore e apprendimento usano
sempre il valore istantaneo. La temperatura in ingresso non va mediata (§3): lì una media crea
ritardo, qui toglie solo il rumore. La media si ferma durante una finestra aperta.

Su ESP32 il costo è trascurabile; sul Mega in media circa 30 ms per `update`, con picchi
di 0,5 s (1 s con orizzonte di 24 h) quando si cerca l'ora di pre-accensione (§16).

---

## 5. Apprendimento pesato per affidabilità

### 5.1 Cosa si stima e quando

| Parametro | Condizione di stima | Metodo |
| :--- | :--- | :--- |
| `k` | tratti OFF con `h < 0,3` (peso pieno fino a 0,05), `q_prior` piccolo, `T_ext` valida, ≥ 20 min con calo ≥ 0,3 °C oppure ≥ 45 min; e gli eventi (§5.7) | **traiettoria** del modello in forma integrale: `T − T0 − ∫(q + P·h·φ)dt = a − k·∫(T − T_ext)dt`, minimi quadrati con intercetta; il calore residuo dei termosifoni è sottratto |
| `P` | tratti ON con `h > 0,6`, ≥ 20 min; e gli eventi (§5.7) | stessa forma integrale: `T − T0 − ∫(q − k(T − T_ext))dt = a + P·∫h·φ dt` |
| `τ_rad` | eventi (§5.7) | stima congiunta con `k` e `P` su 7 termosifoni virtuali |
| `L` | a ogni ON con `h < 0,5` (senza sonde); a ogni ON con `h < 0,2` e mandata a regime nota (con sonde) | senza sonde: percorso "ombra" senza riscaldamento, primo superamento di 0,12 °C meno il tempo che un ritardo del primo ordine impiega ad accumularlo; con sonde: tempo dal comando al 50 % della salita della mandata verso `Tf_reg`, peso pieno |
| profilo `q` | giorni feriali, affidabilità ≥ soglia, confidenza di `k` ≥ 80 % e di `τ_rad` ≥ 50 % (§4.4), termosifoni quasi freddi (`h < 0,3`), niente vacanza/assenza | media oraria, poi media mobile esponenziale (0,2 per giorno) |
| `h_cut` (carica "termosifoni caldi") | a ogni ON con `h < 0,2`, solo con le sonde | carica stimata quando il ritorno ha fatto il 90 % della salita verso `Tr_reg` (con `Tr_reg` ignoto: quando `mandata − ritorno` scende sotto `pulse_dt_c`, §9.6) |
| `Tf_reg`, `Tr_reg` | sonde valide, riscaldamento acceso da ≥ 20 min, mandata e ritorno stabili (scarto < 0,25 °C dalla media degli ultimi ~5 min) **e circuito che riceve calore**: `mandata − ritorno` ≥ 3 °C e ≥ metà di quella a regime (0.2.5, §24.1) | media mobile lenta (≈ 3 h di dati a regime) entro 5 °C dal valore noto; oltre, nuovo regime dopo 15 min di mandata stabile, con `P` riscalata. La prima misura sostituisce `t_flow_c` |

`q_prior` è il valore del profilo per l'ora corrente nei giorni feriali di casa abitata;
vale 0 nei festivi e **sempre 0 con la casa vuota** (vacanza o giornata fuori).

Senza `T_ext` (§10) `k` resta congelato e la `T_ext` virtuale assorbe le perdite;
`P` continua a essere stimato rispetto alla `T_ext` virtuale (se aggiornata da meno di
6 h), insieme a `τ_rad`, `L` e al profilo `q`.

Note d'implementazione:

- la regressione lineare della v0.1 sui tratti (pendenza su `(T − T_ext)`) scartava le
  stanze veloci, dove in un'ora la temperatura curva in modo visibile; la forma integrale
  è esatta per l'esponenziale (§18.8);
- `τ_rad` è passato da "eccesso di calore / `P·h0`" (circolo vizioso, v0.1 iniziale) al
  metodo a due finestre (v0.1), poi alla stima congiunta per evento (v0.2): le due finestre
  sottraevano le perdite calcolate con `k`, e nelle stanze veloci `k` e `τ_rad` si
  falsavano a vicenda (§18.8).

### 5.2 Peso di affidabilità `w ∈ [0,1]`

Per ogni finestra o evento si calcola

```text
w = w_fit · w_model · w_span · w_state
```

| Fattore | Formula indicativa | Finestra aperta | Raffreddamento notturno |
| :--- | :--- | :--- | :--- |
| `w_fit`: regolarità | `exp(−(rms_residui / 0,05 °C)²)` sul fit della finestra | curva spezzata → ≈ 0 | curva dolce → ≈ 1 |
| `w_model`: coerenza | `exp(−(\|osservato − previsto\| / s)²)`, con `s = 0,3 + 3·(1 − affidabilità del parametro)` °C/h: largo finché il parametro è poco noto, stretto quando è maturo | crollo → 0 | ≈ 1 |
| `w_span`: informatività | `min(1, durata/60 min) · (0,3 + 0,7·min(1, ΔT/0,3 °C))` | breve → basso | lunga → 1 |
| `w_state`: condizioni | 1 se le condizioni di §5.1 valgono, altrimenti 0 | | |
| casa vuota di notte | × 1,5 (§5.6) | | |

`s` di `w_model` si allarga anche con l'errore che il modello può plausibilmente avere
finché il parametro è poco noto: `(1 − c_k)·(T − T_ext)·(1/2 h − k)` per `k`,
`(1 − c_P)·(P_max − P)·h·φ` per `P`. Gli eventi (`L`, identificazione §5.7) hanno pesi
propri.

### 5.3 Aggiornamento, guadagno, oblio

Per ogni parametro θ si accumula l'informazione `W`:

```text
W ← min(W + w, W_max)
θ ← θ + (w / W) · (θ_stima − θ)        poi saturato ai limiti di plausibilità
```

- All'inizio `W` è piccolo: il guadagno è alto e l'apprendimento rapido.
- A regime il guadagno minimo è `1/W_max`: è l'**oblio stagionale**, tarato su un tempo di
  dimezzamento di circa 2 settimane di dati buoni (es. per `k`, circa 14 notti).
- Un singolo dato anche molto affidabile non sposta un parametro maturo più di quanto
  pesa: ogni passo è limitato a ±20 % del valore corrente (±50 % finché `W < 2`), con un
  minimo assoluto per i parametri piccoli (`L` 3 min, `τ_rad` 5 min, `h_cut` 0,1).

| Parametro | `W_max` (oblio) | `W` per affidabilità piena |
| :--- | :--- | :--- |
| `k` | 80 | 8 |
| `P` | 60 | 6 |
| `τ_rad` | 100 | 8 |
| `L` | 100 | 8 |
| `T_ext` virtuale | 30 | 4 |
| `h_cut` | 20 | — |

`L` si stima come media e dispersione (media mobile esponenziale della deviazione
assoluta). La pre-accensione usa `L_media + 0,5·dispersione`, così i ritardi dovuti
all'acqua sanitaria sono coperti.

### 5.4 Anomalie

Un evento è anomalo quando lo scarto tra la pendenza osservata (regressione sugli ultimi
8 minuti) e quella del modello resta oltre soglia per ≥ 3 minuti. La soglia è
`1,5·(1 + 2·(1 − affidabilità))` °C/h più un margine per il modello non ancora affidabile:
`u_k = (1 − c_k)·(T − T_ext)·(1/2 h − k)` sul lato del raffreddamento,
`u_P = (1 − c_P)·(P_max − P)·h·φ` sul lato del riscaldamento. È la pendenza in più che la
stanza avrebbe se fosse la più veloce plausibile (o con i termosifoni più potenti): senza,
un modello iniziale lontano dal vero vedeva anomalie a ogni spegnimento, bloccava
l'apprendimento e non si correggeva mai (§18.8). A confidenza piena il margine è nullo.
L'evento finisce dopo 5 minuti con lo scarto dentro metà della banda.
È il caso di una finestra aperta, del forno acceso con la stanza vuota, o del bagno che
accende i termosifoni senza che `heat_actual` lo sappia. Quando succede:

- si calcola la **gravità** dell'evento, che dipende da quanto è stato forte lo scarto
  e da quanto è durato:
  `g = (∫ |osservato − previsto| dt) / (soglia · 10 min)`, saturata in [1, 3];
- l'apprendimento si blocca per tutta la durata dell'evento **più un tempo di attesa
  proporzionale alla gravità**: `60 min · (g + 1) / 2`, cioè **da 60 a 120 min**. Una
  finestra aperta con un crollo netto arriva al massimo, una breve cucinata resta vicino
  a 60. Il tempo di attesa serve perché pareti e arredi tornano all'equilibrio molto
  dopo che il segnale è rientrato;
- se durante l'attesa arriva un nuovo evento, l'attesa riparte dal valore più lungo;
- la regolazione continua e l'osservatore assorbe la differenza in `q`;
- un calo anomalo diventa candidato "finestra aperta" (§9.5).

### 5.5 Affidabilità esposta

Si espone un solo valore, 0–100 %:
`30 %·max(c_k, c_Tev) + 30 %·c_P + 20 %·c_τ + 20 %·c_L`, con `c = min(1, W / W_piena)`
(tabella di §5.3). Sotto `conf_min` (default 30 %) si resta in modalità BASIC (§10).

### 5.6 Casa vuota (vacanza e giornata fuori)

Con la casa vuota non ci sono persone né cucina; nella **fascia notturna** (default
22:00–05:00, `night_start_min` / `night_end_min`) non c'è nemmeno il sole. Sono i dati più
puliti per il modello:

- `q_prior = 0` per tutta l'assenza (il profilo della casa abitata non vale);
- di notte l'osservatore tiene `q` vicino a 0 (varianza di processo ridotta da 0,6 a
  0,1 °C/h per √h e richiamo verso 0 con costante 30 min), così gli scarti vengono
  attribuiti a dispersioni e termosifoni;
- segmenti ed eventi interamente nella notte di casa vuota pesano **× 1,5** (`k`, `P`,
  `T_ext` virtuale, `τ_rad`, `L`);
- di giorno, in assenza, l'unico disturbo è il sole: nessun segnale dedicato, si accetta
  l'imprecisione e l'apprendimento resta quello normale;
- il profilo `q` non viene aggiornato in assenza.

Nessun ciclo di prova: i termosifoni si accendono solo se lo chiede la temperatura di
vacanza impostata (`set_vacation(fine, temp)`) o la pre-accensione del rientro, e quei
dati arrivano con affidabilità alta.

### 5.7 Identificazione per evento (`k`, `P`, `τ_rad` insieme)

Imparare un parametro alla volta usando gli altri come veri funziona quando i loro effetti
sono separati nel tempo (casa lenta); in una stanza veloce si sovrappongono negli stessi
minuti e le stime si falsano a vicenda. L'evento li stima **insieme**:

- **sette termosifoni virtuali**, uno per candidato `τ_rad` (6, 10, 16, 25, 40, 64,
  100 min), sono simulati sempre dal comando reale con il ritardo `L` appreso: per ogni
  ipotesi la carica è nota in ogni momento. L'incertezza iniziale si esaurisce dopo circa
  3 volte la costante più lunga: gli eventi partono dopo 5 h di simulazione continua (di
  nuovo dopo un salto di tempo);
- **un evento** inizia a ogni accensione e si chiude alla prima accensione dopo uno
  spegnimento trascorsi almeno 90 min, oppure dopo 2 h di spento o 5 h in tutto; valido con
  almeno 10 min di acceso e 20 di spento;
- per ogni candidato la traiettoria è lineare in `k`, `P` e un'intercetta:
  `T − T0 − ∫q_prior dt = −k·∫(T − T_ext)dt + P·∫h_τ·φ dt + a`, minimi quadrati 3×3
  accumulati senza memorizzare dati. `q` non è un'incognita: in poche ore un apporto
  costante e le perdite si confondono;
- vince il candidato con l'errore più basso; `τ_rad` è rifinito con una parabola sui vicini
  (scala logaritmica), `k` e `P` sono quelli del candidato;
- pesi: qualità dell'adattamento (`exp(−(rms/0,05)²)`), separabilità (incertezza di `k` e
  `P` nel sistema, con un campione indipendente ogni mezz'ora), nitidezza del minimo per
  `τ_rad` (minimo sul primo o sull'ultimo candidato: scartato). Un evento pesa come un
  tratto buono;
- nelle case lente l'evento pesa poco su `k` (in poche ore si vede poco) e lavorano i
  tratti; nelle stanze veloci è la fonte principale;
- senza sonda esterna (`INDOOR_ONLY`) gli eventi usano la `T_ext` virtuale, se aggiornata
  da meno di 6 h, e aggiornano solo `P` e `τ_rad`: `k` resta congelato (§10). Senza questo
  `τ_rad` non si imparava più in quel modo, perché il metodo a due finestre è stato tolto;
- costo: 7 esponenziali per `update`, circa 340 byte di stato.

**Campo supportato**: `1/k` ≥ **10 h** (fino alla 0.2.0: 5 h), **con o senza sonde** di mandata
e ritorno. Le case vere stanno sopra: in inverno in maggioranza fra 15 e 55 h (§20.2). Con
20 °C di differenza dall'esterno, 10 h vuol dire perdere 2 °C all'ora. Criteri, verificati nei test su una
scansione di 28 giorni ripetuta con 8 semi casuali (§15):

- sulla **mediana** degli 8 risultati: arrivo medio ≤ 0,25 °C, arrivo massimo ≤ 0,6 °C,
  `1/k` e `τ_rad` entro ±25 % dal vero, nessuna finestra falsa;
- sul **caso peggiore** degli 8: arrivo massimo ≤ 1,0 °C, nessuna finestra falsa.

Un solo risultato non basta: il massimo su 24 partenze dipende dalla traiettoria, che cambia
con il seme casuale e con la libreria matematica (glibc e MSVC arrotondano `expf` in modo
diverso e dopo qualche giorno le simulazioni si separano). Criteri tarati su una sola
traiettoria passano per caso su una piattaforma e falliscono sull'altra (prima esecuzione
del CI, §16).

Sotto i 10 h la regolazione funziona ancora, ma l'arrivo non è garantito e i test riportano i
risultati senza verificarli. Il limite interno di apprendimento resta 2 h
(`SMART_THERMAL_HOUSE_TAU_MIN_H`): alzarlo a 10 h non cambia nulla nelle stanze normali ma, con
una sonda che segue l'aria, in alcuni casi blocca l'apprendimento e fa comparire false
finestre. Un `1/k` appreso molto basso è inoltre un indizio di sonda messa male (§11.1). Misure
delle stanze veloci in §18.8.

---

## 6. Logica di controllo

### 6.1 Linea temporale del setpoint

Tutte le decisioni leggono la funzione **`S(t)`**, il setpoint effettivo a un istante
futuro, che compone in ordine di priorità:

```text
vacanza  >  override  >  programma settimanale        poi    max(·, antigelo 5 °C)
```

Le funzioni di previsione (pre-accensione, spegnimento anticipato, blocco delle
accensioni brevi) vedono così anche il rientro dalla vacanza e la fine di un override.
Con una temperatura al rientro (§8) la vacanza e l'assenza continuano per `return_hold_min`
dopo l'ora di rientro, a quella temperatura.
Per calcolare giorno e minuto di un istante futuro si somma un delta all'ora locale
corrente; un cambio d'ora legale dentro l'orizzonte viene ignorato, con errore massimo
di 1 h solo in quelle due notti.

### 6.2 Ordine di valutazione a ogni `update`

0. **Accensione forzata attiva** (§8, `force_on_for`) → ON, indipendentemente dalla
   temperatura, dalla finestra aperta e dal guasto del sensore. Unico limite: la
   soglia di sicurezza `force_max_c`, se impostata.
1. **Impulso "scalda termosifoni" attivo** (§9.6) → ON, anche con finestra aperta o
   sensore guasto, senza limite di temperatura della stanza.
2. **Guasto del sensore interno** → comportamento configurabile (§10): default OFF.
3. **Antigelo**: `T < 5,0 °C` → ON, finché `T ≥ 5,5 °C`. Vale sopra tutto ciò che segue.
4. **Finestra aperta attiva** (§9.5) → OFF.
Dal punto 5 in poi vale un principio unico (*0.2.0*, dopo la prima prova su un impianto:
§19): **accensione e spegnimento leggono la stessa previsione, con due soglie che
dipendono dallo stato dell'uscita**. Così c'è una vera isteresi senza memorizzare divieti:
la previsione si ricalcola a ogni `update` con lo stato di quel minuto (temperatura, carica
dei termosifoni, apporti, setpoint) e un divieto cade da solo quando la previsione cambia.
Con la 0.1.0 accensione e spegnimento usavano criteri diversi (accensione sulla temperatura,
spegnimento sul picco; inizio e fine della pre-accensione sullo stesso valore; fine fascia
che vietava anche di ripartire) e con i termosifoni carichi l'uscita cambiava a ogni minuto:
il primo giorno 6 accensioni su 12 sono durate 1–2 minuti.

5. **Pre-accensione**: per ogni cambio verso l'alto di `S(t)` entro l'orizzonte (tetto
   configurabile, 0 = solo limite di sicurezza a 24 h), con obiettivo
   `G = S_next − margine_arrivo`:
   - **parte** se la stanza è sotto `G − 0,1` (`hyst_low_c`) e
     `now + predict_time_to_reach(G) ≥ t_cambio`; la condizione è monotona: ogni minuto
     di attesa la stanza è più fredda. Con la caldaia già accesa la domanda è "se spengo
     adesso e riaccendo fra un minuto arrivo ancora in tempo?": spegnere e riaccendere
     costa di nuovo il ritardo della caldaia, e un minuto spento fra regolazione e
     pre-accensione faceva arrivare tardi. Parte solo se accendere adesso alza la stanza
     all'ora del cambio di almeno 0,05 °C: negli ultimi minuti il calore arriverebbe dopo
     il cambio (in `BASIC`: solo se il cambio è più lontano di `L` + 1 min);
   - **finisce** all'ora del cambio, oppure prima, in `FULL`, secondo `preheat_end_mode`
     (differenze in §9.1):
     - **continuo** (`SMART_THERMAL_PREHEAT_END_CONTINUOUS`, default dalla 0.2.1): `G` è
       assicurato **e** il calore residuo basta anche per il nuovo setpoint, cioè il picco
       previsto spegnendo adesso è `≥ S_next + 0,1` (`hyst_high_c`), lo stesso criterio con
       cui spegne la regolazione. Altrimenti resta accesa e al cambio subentra la
       regolazione;
     - **anticipato** (`SMART_THERMAL_PREHEAT_END_EARLY`, comportamento della 0.2.0): basta
       che `G` sia assicurato.

     `G` è assicurato quando la stanza ci è già arrivata o quando la simulazione "spengo
     adesso" ci arriva entro l'ora del cambio.
     In `BASIC` il modello non è ancora appreso: la pre-accensione resta fino a `G`,
     qualunque sia il modo.
6. **Regolazione** su `S_now`, predittiva, con soglie a `S_now ± 0,1 °C` (`hyst_low_c`,
   `hyst_high_c`); `picco` = massimo previsto restando spenti da adesso:
   - **da acceso, OFF** se `picco ≥ S_now + 0,1` (spegnimento anticipato); in `BASIC`
     anche se `T ≥ S_now + 0,1`, e sul picco con 0,2 °C di tolleranza in più
     (`picco ≥ S_now + 0,3`): il modello non è ancora affidabile;
   - **da spento, ON** se `T` prevista a `now + L` (restando spenti) è `≤ S_now − 0,1` (in
     `BASIC` la `T` attuale) **e** il calore residuo non basta già: `picco < S_now + 0,1 − δ`
     (in `BASIC` `picco < S_now + 0,3 − δ`). È la regola del picco previsto: sotto
     l'obiettivo ma con i termosifoni caldi e un picco previsto oltre l'obiettivo, la
     caldaia non si accende. `δ` = 0,05 °C è un margine interno di isteresi: senza, un
     picco che oscilla attorno alla soglia per il rumore della sonda accenderebbe e
     spegnerebbe a ogni minuto (fra 0 e 0,1 le differenze nei test sono piccole e senza un
     andamento chiaro);
   - **rete di sicurezza**: il divieto sul picco non vale se la stanza è più di 0,3 °C sotto
     il setpoint (`T ≤ S_now − 0,1 − 0,2`) **e la temperatura misurata non sale** (pendenza
     delle letture degli ultimi minuti ≤ 0). Con `P` o apporti sovrastimati il picco
     previsto può non arrivare mai; lì vale la regola del termostato, qualunque cosa preveda
     il modello. La pendenza misurata serve perché a inizio fascia la stanza è a
     `S − 0,5` (margine di arrivo) e sale con i termosifoni carichi: con la sola soglia la
     rete scattava proprio lì e accendeva e spegneva a ogni minuto.

   La banda di 0,2 °C vale circa 3 passi di quantizzazione del DS18B20 (0,0625 °C) e la `T`
   usata è quella filtrata dall'osservatore. Con la 0.1.0 il design diceva che "questo basta
   contro i pendolamenti, senza tempi minimi": non bastava, perché le due soglie leggevano
   grandezze diverse.
7. **Veti sulla regolazione** (non sulla pre-accensione):
   - **spegnimento anticipato a fine fascia**: se c'è un cambio verso il basso entro `L + 3·τ_rad`
     (al massimo 4 h; fino alla 0.2.4 sempre 4 h, §24.3),
     **e con il setpoint attuale la stanza ha già raggiunto `S_now − 0,1`**, la regolazione
     resta spenta finché `predict_T_at(t_cambio, u=0) ≥ S_now − margine_fine`; da spento
     riparte solo sotto `S_now − margine_fine − 0,1`. "Raggiunto" si azzera a ogni cambio
     di setpoint (programma, override, rientro, vacanza). Il veto serve a sfruttare
     l'inerzia di una stanza già calda, non a evitare di scaldarla: con la 0.1.0 bastava
     arrivare a `S − 0,5` e in una fascia breve il setpoint vero diventava `S − 0,5`;
   - **niente accensioni brevi prima di un cambio verso il basso**: se il prossimo cambio
     verso il basso arriva entro `guardia_breve` (default auto = `L + τ_rad`), e
     `T ≥ S_now − tolleranza_breve` e `T ≥ S_next`, ON viene negato.
8. **Tempi minimi ON/OFF**: disponibili in configurazione ma **disattivati** (0) di
   default: prima la logica deve essere giusta da sola (con la 0.2.0 i test contano le
   accensioni brevi e le limitano, §15). Chi li vuole comunque (es. caldaia che non ama
   cicli brevi) li imposta, 300 s è un valore ragionevole. Non valgono per accensione
   forzata, impulso, antigelo e finestra aperta.

### 6.3 Margine di arrivo

All'ora di inizio fascia l'obiettivo è `S − 0,5 °C` (configurabile). Da quel momento
interviene la regolazione del punto 6:

- nelle giornate fredde il picco previsto resta sotto `S` più a lungo, quindi i
  termosifoni restano accesi ancora per un po' (circa mezz'ora);
- nelle giornate miti l'inerzia basta, il picco previsto supera presto la soglia e il
  sistema spegne quasi subito, evitando il surriscaldamento.

### 6.4 Stati esposti

`SMART_THERMAL_STATE_IDLE`, `_PREHEAT`, `_HEATING`, `_COASTING` (OFF sfruttando il calore
residuo: spegnimento anticipato o fine fascia), `_WINDOW`, `_ANTIFREEZE`, `_FORCED`,
`_FAULT`, `_PULSE` (impulso "scalda termosifoni").

---

## 7. Programmazione settimanale

### 7.1 Modello dati

- **Livelli**: fino a 8, ognuno con nome (max 11 caratteri + `\0`, copiato dentro
  l'oggetto, senza spazi per il formato testuale §7.3), temperatura e flag. Il flag
  `SMART_THERMAL_LEVEL_NOPRE` indica un livello **mai anticipato**: il cambio verso di lui
  si segue solo dall'ora della fascia (es. una fascia breve "al rientro" in cui non conviene
  pagare il preriscaldo). Per comportamenti diversi in fasce diverse si crea un altro livello
  con la stessa temperatura. Esiste un livello speciale riservato
  `OFF` (indice `SMART_THERMAL_LEVEL_OFF`), che equivale al solo antigelo.
- **Punti di cambio**: fino a **10 per giorno**, ognuno con `{minute_of_day, level}`.
  Granularità al minuto. Ogni punto vale fino al punto successivo, **anche oltre la
  mezzanotte e il cambio di settimana** (domenica → lunedì).
- Una settimana interamente vuota equivale a OFF (solo antigelo).
- Antigelo globale fisso a 5,0 °C (configurabile), sempre attivo.

```cpp
typedef struct { char name[12]; int16_t temp_dc; uint8_t flags; } SMART_THERMAL_Level;  // decimi di °C
typedef struct { uint16_t minute; uint8_t level; } SMART_THERMAL_Switch;
typedef struct { uint8_t count; SMART_THERMAL_Switch pts[10]; } SMART_THERMAL_Day;
typedef struct {
    uint16_t            magic, version;      // versione 2: flag dei livelli (inclusi nel CRC)
    uint8_t             level_count;
    SMART_THERMAL_Level levels[8];
    SMART_THERMAL_Day   days[7];
    uint16_t            crc;
} SMART_THERMAL_Program;     // ≈ 340 byte su AVR
```

`SMART_THERMAL_Program` è la vista in memoria, comoda per costruire un programma da
codice. Per salvare o trasferire il programma si usano gli export portabili di §12.

### 7.2 API (core snake_case; la facade deriva i nomi camelCase)

```cpp
// livelli
int8_t  add_level(const char* name, float temp_c);               // indice o -1
bool    set_level(uint8_t idx, const char* name, float temp_c);
bool    get_level(uint8_t idx, char* name_out, float* temp_out) const;
bool    set_level_flags(uint8_t idx, uint8_t flags);              // SMART_THERMAL_LEVEL_NOPRE
uint8_t get_level_flags(uint8_t idx) const;
uint8_t get_level_count() const;

// giorni
bool    set_day(uint8_t dow, const SMART_THERMAL_Switch* pts, uint8_t n);  // valida e ordina
uint8_t get_day(uint8_t dow, SMART_THERMAL_Switch* pts_out, uint8_t max) const;
bool    copy_day(uint8_t from_dow, uint8_t to_mask);              // es. SMART_THERMAL_WEEKDAYS
bool    clear_day(uint8_t dow);

// programma intero
SMART_THERMAL_Err set_program(const SMART_THERMAL_Program* p);   // validazione completa + CRC
void              get_program(SMART_THERMAL_Program* p) const;   // riempie magic/version/crc
void              print_program(void (*write)(const char* line)) const;  // testo leggibile
size_t            export_program_bin(uint8_t* buf, size_t size) const;  // byte portabili (§12)
SMART_THERMAL_Err import_program_bin(const uint8_t* buf, size_t len);

// interrogazione
float   get_setpoint_at(uint8_t dow, uint16_t minute) const;
bool    get_next_change(SMART_THERMAL_Change* out) const;   // riferito all'ultimo update
```

`print_program` produce le righe del formato testuale (§7.3), raggruppando i giorni
uguali consecutivi: `D Mon-Fri 06:00=Comfort 08:30=Eco 17:30=Comfort 22:30=Notte`.
Con la callback funziona sia con `Serial.print` sia con `ESP_LOGI`/`printf`.

Errori di validazione (`SMART_THERMAL_Err`): `OK`, `ERR_LEVEL`, `ERR_TEMP_RANGE`
(5–30 °C), `ERR_ORDER` (minuti duplicati), `ERR_COUNT`, `ERR_CRC`, `ERR_VERSION`,
`ERR_SYNTAX` (§7.3).

### 7.3 Formato testuale del programma

Lo stesso formato in uscita (`print_program`) e in ingresso (`parse_line`): quello che
si stampa si può reincollare così com'è. Una riga per comando, giorni in inglese a 3
lettere (pubblicazione internazionale) oppure numeri 1–7 (1 = lunedì).

```text
L Comfort 21.0                 ← crea o modifica il livello "Comfort"
L Notte 18.0
L Eco 17.0
L Rientro 19.0 nopre           ← livello mai anticipato
D Mon-Fri 06:00=Comfort 08:30=Eco 17:30=Comfort 22:30=Notte
D Sat,Sun 08:00=Comfort 23:30=Notte
D Wed 06:00=Comfort 22:30=Notte  ← una riga successiva sovrascrive solo quel giorno
```

```cpp
SMART_THERMAL_Err parse_line(const char* line, uint8_t* err_pos);  // applica subito se valida
void              print_program(void (*write)(const char* line)) const;
```

- `parse_line()` è **unico** e smista in base alla prima lettera: `L`, `D` al programma,
  `M`, `W`, `Q` al modello appreso (§12.1).
- Ogni riga è atomica: se è sbagliata non modifica nulla, e `err_pos` indica il
  carattere che ha causato l'errore (per rispondere "errore alla colonna 14").
- Livelli richiamati per nome o per indice.
- Una riga `L` descrive il livello per intero: senza la parola `nopre` il flag viene tolto.
  Così ciò che si stampa si rilegge identico.
- Costo su AVR (misurato sul Mega): circa 2,5 KB di flash per il parser del programma,
  nessuna RAM aggiuntiva se non lo stack della riga. Escludibile con
  `#define SMART_THERMAL_NO_TEXT`.

Confine di responsabilità con il codice esterno (es. bot Telegram):

| Nella libreria | Nel codice esterno |
| :--- | :--- |
| Formato testuale del **programma** (è legato al modello dati e alla sua validazione) | Trasporto: Telegram, seriale tra Mega ed ESP01, MQTT… |
| Formato testuale del **modello appreso** (§12.1) | |
| API strutturate per override, vacanza, giornata fuori, accensione forzata, impulso, diagnostica (nessun comando testuale) | Comandi utente (`/fuori 18:30`, `/stato`, `/boost 22 30`), autenticazione, testi dei messaggi, lingua |
| | Salvataggio in EEPROM/NVS |

---

## 8. Override e vacanza

```cpp
void set_override_until_next(float temp_c);                  // fino al prossimo punto di cambio
void set_override_for(float temp_c, uint16_t minutes);       // per N minuti
void set_override_manual(float temp_c);                      // finché non viene annullato
void set_away_until(uint8_t hour, uint8_t minute, float temp_c); // giornata fuori, rientro alle hh:mm
void force_on_for(uint16_t minutes);                         // ON per N minuti, ignora la temperatura
void clear_force();
void heat_radiators();                                       // impulso "scalda termosifoni" (§9.6)
void clear_heat_radiators();
void clear_override();
void set_vacation(uint32_t end_mono_s, float temp_c);        // temp_c = NAN → solo antigelo
void clear_vacation();
```

- La fine della vacanza è espressa nella **stessa scala di `mono_s`** che il chiamante
  passa a `update`, cioè lo stesso orologio. Il confronto è sicuro rispetto al wrap.
- Il rientro dalla vacanza è un cambio verso l'alto di `S(t)`: la pre-accensione
  scatta da sola per farti trovare la casa calda.
- Gli override valgono anche per la pre-accensione futura: `S(t)` riflette la loro
  scadenza.
- **Accensione forzata** (`force_on_for`):
  - uscita ON per `minutes` minuti (1–240), qualunque sia la temperatura; poi si torna
    alla logica normale;
  - è indipendente dagli override di setpoint: un override attivo resta valido e
    riprende alla fine della forzatura;
  - sicurezza opzionale: se `force_max_c` > 0 e la stanza la supera, la forzatura
    termina in anticipo. Default 0 = disattivata;
  - l'apprendimento continua: un lungo ON è anzi un buon dato per stimare `P`;
  - `clear_force()` la annulla; `get_force_remaining_min()` dice quanto manca.
- **Giornata fuori con ora di rientro** (`set_away_until`):
  - fino all'ora di rientro vale `temp_c`, dove `NAN` significa solo antigelo;
  - poi riprende il programma, e la pre-accensione fa trovare la casa al setpoint
    programmato a quell'ora, meno il margine di arrivo;
  - l'ora si esprime in ora locale, il formato più comodo da un comando remoto ("rientro
    alle 18:30"). Se è già passata, vale per il giorno dopo;
  - durante l'assenza il profilo degli apporti interni non viene appreso (§4.4), ma i
    dati notturni pesano di più per il modello (§5.6). Lo stesso vale per la vacanza.
- **Temperatura al rientro**:
  `set_vacation(end_mono_s, temp_c, return_temp_c = NAN)` e
  `set_away_until(hour, minute, temp_c, return_temp_c = NAN)`; le chiamate esistenti non
  cambiano (parametro di default, anche nella facade).
  - Con `return_temp_c` valida, all'ora del rientro vacanza o assenza diventano un override
    a tempo (`set_override_for`) a `return_temp_c` per `return_hold_min` minuti (default 60,
    §14), poi riprende il programma. Copre il riscaldamento fino alla temperatura e ci resta
    un po', senza esagerare.
  - `S(t)` (§6.1) contiene già quell'ora: la pre-accensione fa trovare la casa a
    `return_temp_c − margine di arrivo` all'ora del rientro.
  - Vale in entrambe le direzioni (anche più bassa del programma) e sopra il programma per
    tutta l'ora, anche se nel frattempo cade un punto di cambio.
  - Il tratto di rientro dopo una vacanza fa parte della vacanza: vale anche sopra un
    override impostato prima (vacanza > override > programma resta vero).
  - `NAN` = comportamento attuale: al rientro riprende il programma.
  - `get_vacation(&end, &temp, &return_temp)` (terzo puntatore facoltativo) e
    `SMART_THERMAL_OverrideInfo::return_temp_c` (durante l'assenza) la restituiscono; dopo
    il rientro `get_override_info()` mostra l'override a tempo.
  - Dall'ora del rientro la casa non è più vuota: il profilo degli apporti riprende (§4.4).
- **Persistenza**: vacanza, assenza e override (compresa `return_temp_c`) non vengono
  salvati dalla libreria; dopo un riavvio li reimposta il programma principale.
- **Livelli al posto delle temperature** (*0.2.0*): ogni funzione che chiede una
  temperatura (override, assenza, vacanza, temperature al rientro) accetta anche il nome di
  un livello del programma. Il parametro è un piccolo tipo, `SMART_THERMAL_Setpoint`, che
  si costruisce da sé da un `float` o da un nome:

  ```cpp
  room.set_override_for("Comfort", 60);            // livello
  room.set_override_for(21.5f, 60);                // temperatura, come prima
  room.set_away_until(18, 30, 16.0f, "Comfort");   // assenza a 16 °C, rientro a Comfort
  room.set_vacation(end_mono_s, "Eco", "Comfort");
  ```

  - il codice esistente compila uguale; l'unica eccezione è lo `0` intero
    (`set_override_for(0, 60)`), ambiguo fra temperatura e nome: si scrive `0.0f` o `NAN`;
  - **legame vivo**: se la temperatura del livello cambia mentre l'override, l'assenza o
    la vacanza sono attivi, vale quella nuova (anche per il rientro, giorni dopo).
    Internamente si tiene l'indice del livello e il suo nome; se il programma viene
    sostituito il livello si ritrova per nome, e se non esiste più resta l'ultima
    temperatura nota;
  - `"OFF"` = solo antigelo, come nelle righe `D` e come `NAN`;
  - un nome sconosciuto non cambia nulla e la funzione restituisce `false` (le funzioni
    di override restituiscono ora `bool`, il codice esistente non se ne accorge);
  - `get_override_info()` e `get_vacation()` indicano anche il livello, se c'è (indice,
    `SMART_THERMAL_LEVEL_OFF` = nessuno), per esempio per un comando di stato remoto.
- Tutti gli override sono **solo API**: i comandi testuali o remoti li costruisce il codice
  esterno.

---

## 9. Funzioni di comfort e risparmio

### 9.1 Pre-accensione

Vedi §6.2 punto 5. Il tetto massimo è configurabile e disattivabile (0 = solo il limite
di sicurezza a 24 h). I cambi verso un livello `nopre` (§7.1) non vengono mai anticipati,
né nella pre-accensione predittiva né in quella fissa di `BASIC`, e
`get_preheat_start_in_min()` non li annuncia. Vacanza, override e `OFF` non hanno flag.

**Fine della pre-accensione: i due modi** (`preheat_end_mode`). L'ora di inizio e
l'obiettivo all'inizio della fascia (`G = S − margine`) sono gli stessi; cambia solo quando
la caldaia si può fermare prima della fascia.

| | Continuo (default) | Anticipato |
| :--- | :--- | :--- |
| Domanda | "se spengo, la regolazione dovrà riaccendere?" | "se spengo, arrivo a `S − margine` in tempo?" |
| Si ferma quando | `G` assicurato e picco previsto ≥ `S + 0,1` | `G` assicurato |
| All'inizio della fascia | di solito caldaia ancora accesa, poi la spegne la regolazione | di solito caldaia già spenta da qualche minuto |
| Poi | la stanza continua a salire verso `S` | la regolazione riaccende: ritardo della caldaia e carica dei termosifoni da capo, stanza ferma vicino a `S − margine` per 20–30 min |
| Temperatura all'inizio | `S − margine` o poco sopra | più vicina a `S − margine` |
| Accensioni | una per fascia | spesso due |
| Ore di caldaia | uguali o poco meno | uguali o poco più |

Quando sceglierli: **continuo** nel caso normale. **Anticipato** se si vuole la caldaia
spenta il prima possibile prima della fascia e va bene restare vicino a `S − margine` nella
prima mezz'ora. Non fa risparmiare: il calore non dato prima si dà subito dopo. In `BASIC` e
con i livelli `nopre` i due modi coincidono. Misure in §20.

### 9.2 Spegnimento anticipato (anti-overshoot)

Vedi §6.2 punto 6.

### 9.3 Spegnimento anticipato a fine fascia

Vedi §6.2 punto 7, primo veto. Margine di fine fascia configurabile (default 0,5 °C).

### 9.4 Nessuna accensione breve prima di un cambio verso il basso

Vedi §6.2 punto 7, secondo veto.

### 9.5 Finestra aperta

Approccio tipico delle valvole termostatiche smart: rilevamento dal calo rapido, stop
del riscaldamento per un tempo limitato, poi ripresa. La chiusura non si rileva
direttamente, quindi la si stima.

- **Rilevamento**, con due regole: basta una delle due.

  **Rapida** (0.2.2), per una finestra aperta del tutto; circa 2 minuti:
  - negli ultimi 3 minuti circa le letture non risalgono mai e scendono almeno due volte: una
    sola lettura sbagliata non basta;
  - il calo, misurato dal **minimo** dei minuti precedenti (fino a 10), è almeno
    `window_drop_c` (0,25 °C) più quello che la stanza può perdere da sola nello stesso tempo,
    `u_k + k·(T − T_ext)`. Partire dal minimo distingue la finestra dal rumore, che va su e
    giù. Con i default sono circa 5 °C/h oltre il raffreddamento normale;
  - il calo supera anche `window_slope_c_h` più lo stesso margine, se la si alza.

  **Lenta**, per una finestra socchiusa; per ≥ 3 campioni consecutivi valgono insieme:
  - la pendenza osservata negli ultimi 8 minuti è più negativa di quella prevista di almeno
    `window_slope_c_h + u_k + k·(T − T_ext)`: una finestra aperta almeno raddoppia le
    perdite (`u_k`, margine per il modello non ancora affidabile, §5.4);
  - la stanza si raffredda davvero più in fretta di quanto farebbe a termosifoni spenti:
    pendenza ≤ `−(window_slope_c_h + k·(T − T_ext))`. Senza questa condizione una caldaia
    in ritardo (acqua sanitaria) in una stanza veloce con `P` alto sembrava una finestra;
  - il calo assoluto è ≥ 0,25 °C.

  Nella casa di riferimento la soglia è circa 3,8 °C/h; una finestra vera produce 30–40 °C/h.
- **Azione**: OFF, stato `WINDOW`. L'antigelo resta comunque prioritario.
- **Fine** alla prima di queste condizioni, le prime due dopo almeno 5 minuti di stop:
  - **risalita netta** (0.2.3): negli ultimi 3 minuti circa le letture non scendono mai, salgono
    almeno due volte e in tutto di almeno 0,15 °C, e la stanza ha recuperato almeno un quarto
    del calo. A caldaia spenta è il segno che l'aria torna alla temperatura dei muri;
  - **recupero**: per 5 minuti consecutivi la pendenza su 8 minuti torna ≥ quella prevista meno
    0,5 °C/h, cioè la stanza smette di crollare;
  - **timeout**: default 30 minuti, configurabile. Dopo il timeout si riprende anche se
    la finestra è ancora aperta.
- **In prova** (0.2.3): nei 10 minuti dopo una fine per risalita o recupero, se la stanza scende
  di nuovo di almeno 0,12 °C oltre il suo raffreddamento normale, era solo una pausa (vento
  calato, calore residuo): la finestra si **riapre subito**. È lo stesso episodio: il timeout
  continua da dov'era e la fine per risalita netta non vale più, resta quella per recupero.
- **Pre-accensione** (0.2.5): durante la prova non parte finché la stanza sta risalendo da sola
  (variazione positiva negli ultimi 3 minuti): quanto manca davvero non si sa ancora.
- **Dopo la fine**: un episodio nuovo è possibile solo dopo 10 minuti. Apprendimento
  bloccato per 60–120 minuti in base alla gravità (§5.4).
- Disattivabile da configurazione.

### 9.6 Impulso "scalda termosifoni"

Accensione breve al solo scopo di scaldare i termosifoni: dura finché i termosifoni sono
pieni d'acqua calda e iniziano a cedere calore, non fino a `h = 1` (servirebbero ~3·τ).

```cpp
void     heat_radiators();
void     clear_heat_radiators();
bool     is_heating_radiators() const;
uint16_t get_pulse_remaining_min() const;   // stima del modello
float    get_radiator_warm_charge() const;  // h_cut appreso
```

- **Con le sonde di mandata e ritorno** (`t_flow`, `t_return`), ritorno a regime appreso:
  stop quando il ritorno ha fatto il **90 % della salita** dal valore all'avvio
  dell'impulso a `Tr_reg`; se all'avvio mancano meno di 3 °C (termosifoni ancora caldi),
  l'impulso finisce subito. Il ritorno caldo indica che l'acqua calda ha attraversato tutti
  i termosifoni.
- **Con le sonde, ritorno a regime ancora ignoto**: stop quando
  `mandata − ritorno < pulse_dt_c` (default 15 °C), dopo che la differenza è stata sopra la
  soglia almeno una volta **dall'inizio dell'accensione**. Entrambe le cose contano solo mentre
  la caldaia scalda davvero (0.2.4, casistica in §23):
  - la mandata è risalita di almeno 5 °C dal suo minimo da quando il riscaldamento è acceso;
  - ed è ancora entro 5 °C dal massimo raggiunto dopo quel minimo: se scende, la caldaia sta
    servendo l'acqua sanitaria.

  Se la differenza non è mai stata alta e il ritorno è già ad almeno 40 °C (circuito ancora caldo
  dall'accensione precedente) decide la carica stimata, come senza sonde.
- **Senza sonde**: stop quando la carica stimata `h` raggiunge `h_cut`. Il default
  `init_pulse_hcut = 0,33` dà circa 15 minuti con i parametri iniziali (`L` = 5 min,
  `τ_rad` = 25 min). Con l'apprendimento di `L` e `τ_rad` la durata si corregge da sola.
- **Taratura**: a ogni accensione da termosifoni freddi (`h < 0,2`), se le sonde ci sono,
  la carica stimata nell'istante in cui il ritorno arriva al 90 % della salita (o, senza
  `Tr_reg`, in cui `mandata − ritorno` scende sotto soglia, con le stesse condizioni
  dell'impulso) aggiorna `h_cut`. Le sonde tarano così il modello: anche senza sonde, dopo, la durata resta quella
  misurata. `h_cut` fa parte dell'export del modello.
- **Timeout di sicurezza**: `pulse_timeout_min` (default 30 min).
- Nessun tetto di temperatura della stanza; continua con finestra aperta e con sensore
  guasto (in guasto, senza sonde, vale la durata stimata all'avvio dell'impulso).
- Stato `SMART_THERMAL_STATE_PULSE`. A fine impulso torna la logica normale.

---

## 10. Modalità degradate

| Modalità | Condizione | Comportamento |
| :--- | :--- | :--- |
| `FULL` | `t_room` e `t_ext` valide, affidabilità ≥ soglia | modello completo, apprendimento completo |
| `INDOOR_ONLY` | `t_ext` = NAN o non aggiornata da > 30 min (configurabile) | **T_ext virtuale** = `T + (pendenza_OFF − q_prior)/k`, aggiornata solo nei tratti affidabili OFF con `h ≈ 0`, mantenuta altrimenti. Pre-accensione e anti-overshoot attivi. `k` congelato; si apprendono `P` (rispetto alla `T_ext` virtuale), `τ_rad`, `L` e il profilo `q`. Va bene anche come modalità permanente senza sonda esterna. |
| `BASIC` | affidabilità < soglia (primo avvio) | termostato con soglie ±0,1 °C + pre-accensione a tempo fisso (default 60 min, fino all'obiettivo) + spegnimento anticipato e divieto di accensione sul picco previsto con i parametri di default, con 0,2 °C di tolleranza in più (§6.2). Raccoglie dati per l'apprendimento. |
| `NO_SCHEDULE` | ora locale non valida (`LOCAL_OK` assente) | regolazione sull'ultimo setpoint noto (all'avvio: setpoint di fallback, default 18 °C). Nessuna pre-accensione. |
| `FAULT` | `t_room` non valida per > 3 min (configurabile) | uscita = `fault_mode`: **OFF (default)** oppure duty-cycle fisso (es. 10 min ON ogni 60) |

---

## 11. Diagnostica esposta

Getter `const`, senza effetti collaterali:

- `get_output()`, `get_state()`, `get_mode()`;
- `get_setpoint()`, `get_active_level_name()`, `get_next_change(...)`;
- `get_preheat_start_in_min()` (−1 se nessuna pre-accensione prevista);
- `get_predicted_arrival_temp()`: temperatura prevista all'ora del prossimo cambio;
- `get_predicted_peak()`, `get_predicted_overshoot()`;
- `get_virtual_t_ext()` (in `INDOOR_ONLY`);
- `get_house_time_constant_h()` (`1/k`), `get_heating_power()` (`P`),
  `get_radiator_time_constant_min()` (`τ_rad`), `get_boiler_delay_min()` (`L`);
- `get_radiator_charge()` (`h`, 0–1), `get_internal_gain()` (`q̂`);
- `get_model_confidence()` (0–100 %);
- `get_force_remaining_min()`, `get_override_info(...)` (tipo, temperatura, scadenza);
- `is_heating_radiators()`, `get_pulse_remaining_min()`, `get_radiator_warm_charge()`;
- `get_flow_regime_c()`, `get_return_regime_c()` (mandata e ritorno a regime, NAN se ignoti);
- `get_level_flags(idx)`;
- `is_house_empty()` (vacanza o giornata fuori), `get_heat_power_w()`;
- `is_window_open()`, `is_anomaly()`;
- `get_sensor_check()`, `get_sensor_ratio()`: posizione della sonda della stanza (§11.1).

Gli stati del filtro e le finestre di stima **non** vengono esposti. Gli accumulatori `W`
non hanno un getter: compaiono solo nell'export del modello (riga `W`), necessari per
replicare la stanza.

### 11.1 Controllo della sonda della stanza (0.2.1)

Dice se la sonda misura la stanza o solo l'aria. Una sonda appesa in aria, o su un pannello
leggero, a caldaia spenta scende in fretta verso la temperatura dei muri e poi lentamente
insieme a loro: due velocità, mentre il modello ne ha una (§18.9.1). Una sonda su un muro
interno segue tutta la stanza e la velocità relativa resta costante per tutta la notte.

**Misura.** Dopo ogni spegnimento, con la temperatura esterna valida, si confronta la
dispersione relativa verso l'esterno (calo diviso per `∫(T − T_ext) dt`) in due finestre:

- **iniziale**: da 1 h a 2,5 h dopo lo spegnimento;
- **tardiva**: da 3,5 h dopo fino alla riaccensione, a `night_end_min` o a 8,5 h; valida con un
  calo di almeno 0,2 °C e almeno 8 °C·h di differenza accumulata.

Solo fra le 17:00 e `night_end_min` (il sole rallenterebbe la finestra tardiva e darebbe un
falso allarme); niente finestra aperta, salti del tempo o guasti. Il calore residuo dei
termosifoni può solo abbassare il rapporto, quindi non dà falsi allarmi.
`get_sensor_ratio()` è la media di iniziale / tardiva sulle ultime notti (peso 1/8).

**Risposta** (`get_sensor_check()`):

| Valore | Condizione |
| :--- | :--- |
| `SMART_THERMAL_SENSOR_UNKNOWN` | meno di 4 notti utili |
| `SMART_THERMAL_SENSOR_OK` | rapporto sotto 1,4 |
| `SMART_THERMAL_SENSOR_SUSPECT` | rapporto ≥ 1,4, oppure `1/k` appreso con fiducia sotto 8 h (`SMART_THERMAL_HOUSE_TAU_LOW_H`) |

La soglia su `1/k` è 8 h e non 10 perché una stanza vera da 10 h viene appresa fra 9 e 11.

**Limiti.** È solo informativo: non cambia regolazione né apprendimento. `SUSPECT` vuol dire
"controlla la posizione": non distingue una sonda messa male da una stanza davvero leggera. Se
la caldaia riparte sempre entro 4–5 ore di notte (stanza poco isolata, livello notturno alto)
non ci sono notti utili e resta `UNKNOWN`. Non si salva: dopo un riavvio servono altre 4 notti.

**Soglia.** Case simulate a una velocità: 0,5–1,0; a due velocità ma ben collegate: 0,9–1,14;
sonda in aria: 1,8–3,3. Misure in campo: circa 1,1 con la
sonda su un muro interno; con la sonda in aria media 1,8, ma singole notti da 0,9 a 2,5: una
notte sola non basta, da qui la media.

---

## 12. Persistenza ed export portabile

Due export **separati**: il **programma** e il **modello appreso**. Insieme replicano la
stanza, anche da una scheda all'altra (AVR ↔ ESP32). Il chiamante decide dove e quando
salvarli (EEPROM, NVS, file; es. il modello ogni 6 h). La libreria non scrive su memorie
permanenti.

### 12.1 Testo

```text
L Comfort 21.0                                              ← programma (print_program)
D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Notte
M Th=18.45 P=3.181 tau=33.85 L=4.35 Ld=2.63 Tev=nan hc=0.330 Tf=60.0 Tr=49.5  ← modello
W k=75.5 P=37.1 tau=16.6 L=100.0 Tev=0.0 hc=0.0
Q 0.00 0.00 ... 1.00 0.70 0.00 -0.05 0.00
```

| Riga | Chiavi |
| :--- | :--- |
| `M` | `Th` costante di tempo della casa `1/k` (h), `P` (°C/h), `tau` = `τ_rad` (min), `L` e `Ld` media e dispersione del ritardo (min), `Tev` `T_ext` virtuale (°C, `nan` = ignota), `hc` = `h_cut`, `Tf` e `Tr` mandata e ritorno a regime (°C, `nan` = ignoti) |
| `W` | informazione accumulata (`W` di §5.3) di `k`, `P`, `tau`, `L`, `Tev`, `hc` |
| `Q` | 24 valori del profilo orario `q` (°C/h, ore 0–23), passo 0,05 |

Tutte le righe rientrano nell'unico `parse_line()` (§7.3).

**Nessuna versione: import tollerante.** Il formato è a chiavi nominate, quindi i dati
si prendono così come sono:

- chiave sconosciuta (es. aggiunta in una versione futura) → ignorata;
- chiave mancante → il valore attuale resta;
- valore fuori dai limiti di plausibilità (§4.1) → riportato nei limiti;
- valore non numerico → errore di sintassi con colonna, e la riga non cambia nulla;
- `Q` con meno di 24 valori aggiorna solo le prime ore; i valori in più sono ignorati.

Una riga `M` della v0.1 (senza `Tf` e `Tr`) si legge senza modifiche.

Perché serve comunque pensarci: la libreria non ricorda nulla tra un avvio e l'altro, ma
i dati salvati in EEPROM sopravvivono a un aggiornamento del firmware. Al primo avvio con
una libreria più nuova lo sketch rilegge byte scritti dalla versione precedente. Il testo
a chiavi lo gestisce senza perdite.

### 12.2 Binario portabile

```cpp
size_t            export_model_bin(uint8_t* buf, size_t size) const;     // 90 byte
SMART_THERMAL_Err import_model_bin(const uint8_t* buf, size_t len);
size_t            export_program_bin(uint8_t* buf, size_t size) const;   // ≤ 344 byte
SMART_THERMAL_Err import_program_bin(const uint8_t* buf, size_t len);
```

```text
'S' 'T' <formato=2> <tipo 'M'|'P'>  payload  <crc16 lo> <crc16 hi>
modello:   k, P, τ_rad, L, Ld, Tev, h_cut, W×6, Tf_reg, Tr_reg (float32 LE), profilo q[24] (int8)
programma: n_livelli, livelli (nome[12], decimi °C int16 LE, flag u8), 7 giorni (n, n×(minuto u16, livello u8))
```

- Scritto **campo per campo in little-endian**: gli stessi byte su AVR ed ESP32,
  indipendenti dall'allineamento delle strutture.
- Il buffer è del chiamante: la libreria non usa RAM propria
  (`SMART_THERMAL_MODEL_BIN_SIZE`, `SMART_THERMAL_PROGRAM_BIN_MAX`).
- Il byte di formato serve solo a riconoscere il layout. Si scrive il formato 2 e si
  leggono il 2 e l'1 della v0.1 (modello senza `Tf_reg`/`Tr_reg`, che restano ignoti, 82
  byte; programma senza flag, che restano a 0): i dati salvati in EEPROM con la v0.1 restano
  validi. Un formato sconosciuto è rifiutato con `ERR_VERSION`, così lo sketch può ripiegare
  sul testo o sui valori iniziali. CRC-16 contro EEPROM corrotta (`ERR_CRC`).
- Import del modello: valori presi così come sono, riportati nei limiti. Import del
  programma: validazione completa (§7.1), nulla cambia in caso di errore.

### 12.3 Costo sul Mega (misurato, solo se lo sketch le chiama)

Le funzioni non chiamate non vengono collegate (`--gc-sections`), quindi non serve una
`#define` per escluderle.

| Funzioni | Flash |
| :--- | :--- |
| `export_model_bin` + `import_model_bin` | ≈ 3,1 KB |
| `export_program_bin` + `import_program_bin` | ≈ 1,9 KB |
| `print_model` | ≈ 3,8 KB (formattazione dei float) |

---

## 13. Multi-zona (predisposizione, non implementato in v0.1)

Caso previsto: due zone, ognuna con il suo termostato, condividono la caldaia e il circuito.

- **v0.1**: ogni `smart_thermal_room` è indipendente. L'ingresso `heat_actual` permette a
  una stanza di sapere che il riscaldamento era acceso per un'altra causa, e quindi di
  imparare correttamente.
- **Futuro** (solo se costa poco): helper `smart_thermal_group` con 2–4 stanze.
  `output = OR` delle richieste, e lo stato reale torna a ogni stanza via `heat_actual`.
  Una stanza "pilota" non viene penalizzata dalle accensioni chieste dalle altre: le sue
  stime di `τ_rad` e `L` restano valide, il suo `q` assorbe il resto.

---

## 14. Configurazione (default)

| Parametro | Default | Note |
| :--- | :--- | :--- |
| `arrival_margin_c` | 0,5 | obiettivo `S − margine` all'ora di inizio fascia |
| `max_preheat_min` | 240 | 0 = disattivato (limite di sicurezza 24 h) |
| `preheat_end_mode` | continuo | `SMART_THERMAL_PREHEAT_END_CONTINUOUS` / `_EARLY`, fine della pre-accensione (§9.1); un valore sconosciuto vale continuo |
| `hyst_low_c` / `hyst_high_c` | 0,1 / 0,1 | soglie ON/OFF attorno al setpoint |
| `min_on_s` / `min_off_s` | 0 / 0 | disattivati |
| `anomaly_hold_min_min` / `_max_min` | 60 / 120 | blocco dell'apprendimento in base alla gravità |
| `workday_mask` | lun–ven | giorni in cui il profilo `q` si apprende e si usa |
| `antifreeze_c` | 5,0 | isteresi 0,5 |
| `end_coast_enable`, `end_margin_c` | sì, 0,5 | spegnimento anticipato a fine fascia |
| `short_guard_min` | 0 = auto (`L + τ_rad`) | blocco delle accensioni brevi |
| `short_tol_c` | 1,0 | |
| `window_enable` | sì | |
| `window_slope_c_h`, `window_drop_c` | 3,0 / 0,25 | rilevamento |
| `window_timeout_min` | 30 | |
| `ext_stale_min` | 30 | oltre questo tempo si passa a `INDOOR_ONLY` |
| `room_fault_min` | 3 | |
| `fault_mode`, `fault_on_min`, `fault_period_min` | OFF, 10, 60 | |
| `fallback_setpoint_c` | 18,0 | `NO_SCHEDULE` all'avvio |
| `force_max_c` | 0 (off) | limite di sicurezza dell'accensione forzata |
| `basic_preheat_min` | 60 | modalità `BASIC` |
| `t_flow_c` | 0 (off) | correzione EN 442 senza sonde; con le sonde punto di partenza di `Tf_reg` |
| `gain_profile_weight` | 0,5 | peso del profilo `q` nelle predizioni (feriali) |
| `learning_enable` | sì | |
| `conf_min` | 30 % | affidabilità per uscire da `BASIC` |
| `heat_power_on_w` | 100 W | potenza misurata sopra cui il riscaldamento è "acceso" |
| `night_start_min` / `night_end_min` | 22:00 / 05:00 | fascia notturna della casa vuota (§5.6) |
| `pulse_dt_c` | 15 °C | fine impulso finché il ritorno a regime non è appreso: `mandata − ritorno` sotto questa soglia |
| `pulse_timeout_min` | 30 | timeout di sicurezza dell'impulso (max 60) |
| `init_pulse_hcut` | 0,33 | carica iniziale "termosifoni caldi" (≈ 15 min con i parametri iniziali) |
| parametri iniziali `k, P, τ_rad, L` | §4.1 | sovrascrivibili prima dell'apprendimento |
| `return_hold_min` | 60 | durata dell'override a tempo al rientro da vacanza o assenza con `return_temp_c` (§8), 1–240 |

Il terzo giro non aggiunge altri campi di configurazione: soglie e costanti (limiti di
`1/k` e `P`, candidati di `τ_rad`, durata degli eventi, condizioni delle sonde) sono interne.

---

## 15. Esempi e test

- **Esempi** (Arduino ed ESP-IDF): stanza simulata con il modello di §4 e parametri
  "veri" diversi da quelli di default. La libreria li impara dal vivo e la seriale mostra
  stati, previsioni e affidabilità. In più un esempio di caricamento e stampa di
  programma e modello, con copia binaria portabile in una seconda stanza.
- **Benchmark** (Arduino `Benchmark`, ESP-IDF `benchmark_idf`): lo stesso scenario del test
  nativo (`bench_sim.h`, due copie identiche, verificate dalla build PC e dal CI) gira sulla
  scheda alla massima velocità per 28 giorni simulati più 2 con orizzonte di 24 h (caso
  peggiore): circa 30 minuti sul Mega, 720 righe. Prova veloce (circa 12 minuti, finestra
  del giorno 9 compresa) con `-DBENCH_DAYS=10 -DBENCH_STRESS_DAYS=1`.
  Una riga CSV per ora simulata: stanza, uscita, stato, tempo medio e massimo di
  `update()` in µs, memoria minima libera (AVR: RAM tra heap e stack con stack painting;
  ESP32: stack del task), parametri appresi, errore all'arrivo. Commenti `#`, colonne in
  `#cols:`, modello finale in `#M`/`#W`/`#Q`. La build PC scrive lo stesso CSV in
  `test/native/out/bench_pc.csv` come riferimento. Serve a chiudere il punto aperto 2 di
  §16 e a verificare che i calcoli float su AVR diano gli stessi risultati.
- **Logger** `scripts/serial_csv_logger.py`: righe `#` nel file `_info.txt`, intestazione
  da `#cols:`, registrazione automatica alla connessione.
- **Test nativo** (`test/native/`, PC, `SMART_THERMAL_NATIVE`): simulazione di giorni
  interi con `T_ext` variabile, finestre aperte, cucina, ritardi dell'acqua sanitaria (anche
  a metà accensione) e una settimana di vacanza. Casa simulata a uno o due nodi (aria e
  massa), con sonde di mandata e ritorno simulate. Metriche: errore all'ora di arrivo,
  overshoot, finestre false, minuti di anomalia, parametri appresi. In più: export testuale
  e binario (round trip, tolleranza, CRC, formati 1 e 2), `nopre`, impulso con e senza sonde
  e sul ritorno di regime, timeout, riavvio con modello e programma ripristinati,
  scansioni di §5.7 e cambi di programma 15 → 20 °C, con i criteri di accettazione come
  verifiche nel campo supportato: ogni caso verificato gira con 8 semi casuali, criteri
  sulla mediana più un limite sul caso peggiore (§5.7). 163 verifiche, circa 10 s.
  In più: temperatura al rientro (API: assenza e vacanza, pre-accensione, ripresa del
  programma dopo `return_hold_min`, override precedente; casa appresa: rientro alle 23:30 a
  21 °C dopo una giornata a 16 °C, errore mediano 0,13 °C, peggiore 0,34 °C su 8 semi);
  ingresso della temperatura (tabella in §3); `heat_blocked` (§3). Dalla 0.2.0 (§19):
  conteggio delle accensioni brevi (fino a 3 minuti; mediana ≤ 0,2 al giorno, caso peggiore
  ≤ 0,5) e delle fasce mai raggiunte con la caldaia spenta alla fine (nessuna) in tutte le
  case verificate, comprese la casa lenta (50 h) e la media (30 h); fascia di 90 minuti e
  override di un'ora nella casa lenta; modello sbagliato e bloccato (rete di sicurezza);
  livelli al posto delle temperature (legame vivo, nome sconosciuto, `OFF`, programma
  sostituito). Dalla 0.2.1 (§20): ritardo e falsi allarmi della finestra aperta, anche con sonda rumorosa (0.2.2, §21), e sua
  fine, anche con vento a raffiche (0.2.3, §22); impulso con otto avvii diversi (0.2.4, §23); regime dell'acqua, manuale prima di una fascia più bassa e
  pre-accensione dopo una finestra (0.2.5, §24); pause
  della caldaia a inizio fascia (spenta nei 30 min
  prima del cambio, riaccesa entro 30 min dopo) e ore di caldaia nei due modi di fine della
  pre-accensione; controllo della sonda della stanza (§11.1). Stanze sotto 10 h solo
  riportate. 390 verifiche, circa un minuto.
- **CI** (`.github/workflows/native-tests.yml`, `ubuntu-latest`): core con g++
  `-Wall -Wextra -Wconversion -Wsign-conversion -Werror` (anche con
  `SMART_THERMAL_NO_TEXT`), test con `-Wall -Wextra -Werror` ed eseguiti, copie di
  `bench_sim.h` confrontate, riferimento del benchmark generato. Su Linux `unsigned long`
  è a 64 bit: nel core niente letterali `UL`, al loro posto `static_cast<uint32_t>(n)`.
- Verifiche della skill: `check_versions.py`, `arduino-lint`, `pio pkg pack`,
  `compote --dry-run`, build `idf.py` fuori albero, banchi PlatformIO esterni.

Risultati v0.2 (test nativo, casa "vera" con 1/k = 18 h, P = 3,2 °C/h, τ = 35 min,
ritardo 3 min o 9 min con acqua sanitaria, cucina nei feriali, DS18B20 quantizzato):

| Scenario | Errore all'arrivo (medio / max) | Overshoot max | Parametri appresi | v0.1 (arrivo) |
| :--- | :--- | :--- | :--- | :--- |
| Sonda esterna, 28 giorni, finestra aperta il giorno 9 | 0,11 / 0,28 °C | 0,20 °C | 1/k 18,4 h, P 3,21, τ 35, L 4,2 | 0,10 / 0,23 |
| Inverno freddo (Te da −6 a +2 °C) | 0,09 / 0,31 °C | 0,18 °C | 1/k 18,0 h, P 3,27, τ 36 | 0,12 / 0,26 |
| Una settimana di vacanza a 16 °C (giorni 7–14) | 0,09 / 0,36 °C; rientro: −0,04 °C | 0,23 °C | 1/k 19,7 h, P 3,07, τ 31 | 0,09 / 0,31 |
| Solo temperatura interna | 0,23 / 0,47 °C | 0,21 °C | P 2,97, τ 33 | 0,23 / 0,43 |

Stanze veloci, due nodi, sonde e cambi di programma ampi: §5.7 e §18.8, §18.9.1, §18.10.

Impulso "scalda termosifoni" (casa simulata con i parametri iniziali): 16 min senza
sonde; 9 min con sonde (e `h_cut` tarato da 0,33 a 0,17); 9 min sul ritorno a regime
(20 → 50 °C); 30 min di timeout se la caldaia non parte.

Build: Mega 2560, ESP8266 e ESP32 (Arduino), ESP32 ESP-IDF 5.1.1, MSVC `/W4`, avr-g++
`-Wall -Wextra -Wconversion -Wsign-conversion` senza avvisi.

---

## 16. Punti aperti

1. `compote component upload --dry-run` e `arduino-lint` non sono stati eseguiti (non
   installati nell'ambiente di sviluppo): da fare prima del primo rilascio.
2. Benchmark su Mega (18/12/2026, v0.1): risultati identici al riferimento PC, RAM libera
   minima 5,9 KB, `update()` in media 31 ms, picchi di 0,5 s (1 s con orizzonte di 24 h)
   nella ricerca del preriscaldo. Accettabile con una chiamata al minuto; la libreria blocca
   il chiamante per quel tempo, il programma principale ne tiene conto (es. buffer
   seriali). **Da rifare con la v0.2.** Prova del 20/12/2026 (10 + 1 giorni): tempi
   invariati (`update()` in media 31 ms, picchi 0,55 s e 1,07 s con orizzonte di 24 h), RAM
   libera minima 5,2 KB; il modello appreso invece era diverso dal PC già alla seconda ora,
   identico su due Mega diversi. **Causa: errore di compilazione di avr-gcc 7.3.0** (quello
   di PlatformIO e dell'IDE Arduino, `7.3.0-atmel3.6.1-arduino7`). In `seg_add()`, dentro
   `update()` per effetto di LTO, l'ultima riga `_seg.s_model += -_k * dte + ...` usava
   `r31` come registro di appoggio per calcolare l'indirizzo di `s_model` mentre il
   puntatore Z (`r30:r31`) serviva ancora a leggere `_k`: `_k` veniva letto fuori dalla RAM
   (0 nel simulatore, circa 3 sul chip), il tratto risultava incoerente col modello e veniva
   scartato, quindi la scheda non imparava mai dai tratti. Trovato confrontando byte per byte
   l'oggetto stanza fra Mega e simulatore minuto per minuto (primo scarto al minuto 80, un
   solo `float`) e leggendo il disassemblato. Rimedio: il termine del modello si calcola in
   una variabile prima delle somme (commento nel codice). Con il rimedio nessuna build AVR
   degli esempi contiene più la sequenza (controllo automatico sul disassemblato: `ldi r31`
   usato come appoggio e poi Z usato senza ricaricare `r31`) e il Mega torna a coincidere
   con il PC. Il problema è del compilatore e può ripresentarsi altrove con codice diverso:
   il confronto Mega/PC del benchmark resta il controllo che lo rivela.

   Benchmark completo dopo il rimedio (20/12/2026, 28 + 2 giorni, 33 minuti): `update()` in
   media 42 ms, picchi 0,56 s (1,10 s con orizzonte di 24 h), RAM libera minima 5,2 KB,
   errore all'arrivo dal giorno 3 medio 0,14 °C, massimo 0,33 °C. Mega e simulatore AVR
   identici su tutte le 720 righe. Mega e PC identici fino al giorno 6 a meno dell'ultima
   cifra (arrotondamenti di `expf`/`logf`/`powf`), poi le traiettorie si separano: modello
   finale Mega `1/k` 18,4 h, `P` 3,17, `τ` 33,5 min, `L` 4,4 min; PC 18,2 h, 3,27, 35,2 min,
   4,2 min (veri 18 h, 3,2, 35 min, 3 min). Il confronto con la scheda va quindi fatto
   sulle metriche, non riga per riga oltre i primi giorni.
3. Helper multi-zona `smart_thermal_group` (§13).
4. Verifica in campo delle sonde: impulso sul ritorno di regime, `L` misurato,
   carica misurata e taratura di `h_cut`.
5. Job CI su Linux (§15). Prima esecuzione (20/12/2026): il core compila senza avvisi con
   g++ 15 a 64 bit; i test si fermavano su un `/*` dentro un commento (`-Wcomment`,
   corretto). Seconda esecuzione: 3 verifiche delle stanze veloci fallite perché i criteri
   erano tarati su una sola traiettoria; rivisti in verifiche su 8 semi e campo supportato
   da 5 h anche con le sonde (§5.7, §18.8). Terza esecuzione: superata. **Chiuso.**
6. Errore di avr-gcc 7.3.0 (punto 2), da segnalare. Stesso compilatore in PlatformIO
   (`toolchain-atmelavr` 1.70300) e nell'IDE Arduino (pacchetto "Arduino AVR Boards" 1.8.8,
   `avr-gcc 7.3.0-atmel3.6.1-arduino7`).
   1. *Fatto il 20/12/2026.* Riga originale rimessa in `seg_add()` (è nel commento del
      rimedio) in una copia della libreria, benchmark compilato per Mega con le stesse
      opzioni e cercato lo schema nel disassemblato con `scripts/avr_z_clobber_check.py`
      (`avr-objdump -d firmware.elf > firmware.dis`, poi lo script sul file).
      Con avr-gcc 7.3.0 l'errore si riproduce. Con **avr-gcc 16.1.0** (build per Windows di
      ZakKemble/avr-gcc-build) lo schema non c'è e il firmware, eseguito nel simulatore AVR,
      coincide con il PC nelle prime ore: **l'errore è già corretto nelle versioni
      recenti**. Non è stata cercata la versione che lo corregge (fra la 8 e la 16).
   2. Non serve una segnalazione su GCC Bugzilla: la serie 7 non è più mantenuta e la
      versione attuale è corretta.
   3. Da fare: un avviso sul repository della toolchain Arduino (`arduino/toolchain-avr`),
      con la sequenza di istruzioni, l'effetto e l'esito con la 16.1.

   Lo script serve solo a questa indagine: cerca questo schema e nessun altro, quindi non è
   un controllo generale del compilatore e non è nel CI. La protezione vera resta il
   benchmark sulla scheda confrontato col PC. Verificato il 20/12/2026: trova l'errore nel
   firmware del benchmark senza rimedio, nulla nelle build per Mega di `Benchmark`,
   `ScheduleText` e `SimulatedRoom` con il rimedio, nulla con gcc 16.1 senza rimedio. A
   indagine chiusa si decide se tenerlo.
   Il rimedio nella libreria resta comunque, finché Arduino distribuisce la 7.3.
7. Stanze sotto il campo supportato (`1/k` < 10 h, §5.7): regolazione funzionante, arrivo non
   garantito.
8. Stanze a due velocità (sonda in aria o stanza davvero leggera, §20.2): l'arrivo resta nei
   criteri, ma l'apprendimento è sospeso per anomalie fino al 15–20 % del tempo e il modo
   continuo non sempre evita le pause (§20). Prima si sposta la sonda; valutare un modello
   migliore solo se serve davvero.
9. Finestra aperta (§9.5): dopo il timeout di 30 minuti la caldaia riparte anche se la finestra
   è ancora aperta, per scelta (una finestra falsa non deve lasciare la casa fredda). Da
   rivalutare se in campo capita spesso.
10. Stanza a due inerzie mentre si scalda (§24.5): prima l'aria, poi i muri. Servono alcune
    settimane di dati prima di scegliere una strada; la più semplice da provare è imparare `P`
    solo dalle accensioni lunghe.
11. Con termosifoni lenti e accensioni brevi il ritorno non diventa mai stabile e `Tr_reg` può
    restare ignoto per settimane. La 0.2.5 non ne ha più bisogno per riconoscere una caldaia
    regolata diversamente, ma la carica misurata (§18.4) resta spenta.

## 17. Variazioni rispetto al progetto approvato

| Punto | Progetto | Implementazione |
| :--- | :--- | :--- |
| Ingressi | `t_room`, `t_ext`, `heat_actual` | in più `t_flow` e `heat_power_w` (porta aperta, §3) |
| `INDOOR_ONLY` | `k` e `P` congelati | solo `k` congelato, `P` appreso rispetto alla `T_ext` virtuale |
| Stima di `τ_rad` | eccesso di calore / `P·h0` | forma a due finestre, ore tranquille, peso sul cambio di `q̂` (§5.1) |
| Profilo `q` | dati affidabili | anche termosifoni quasi freddi (`h < 0,3`) |
| Segmenti di `P` | `h > 0,9` | `h > 0,6` con normalizzazione su `mean(h·φ)`: a regime le accensioni sono brevi |
| File | `smart_thermal_room`, `smart_thermal_schedule` | core diviso in 8 `.cpp` (§1.1), stesse classi |
| Persistenza | blob `SMART_THERMAL_Params` / `SMART_THERMAL_Program` con magic e versione, dipendenti dalla piattaforma | testo tollerante senza versione + binario portabile con byte di formato (§12); `SMART_THERMAL_Params`, `export_params()`, `import_params()` rimossi |
| Casa vuota | profilo `q` escluso dall'apprendimento | in più: `q_prior = 0`, notte con `q` ≈ 0 e dati pesati × 1,5 (§5.6) |
| Override | forzatura, override di setpoint, assenza, vacanza | in più l'impulso "scalda termosifoni" (§9.6) e l'ingresso `t_return`; temperatura al rientro da vacanza e assenza (§8) |
| Fonte di calore bloccata | proposta: escludere i minuti bloccati anche dalla stima di `L` | solo niente anomalie e finestra: escludere i dati peggiorava arrivo o parametri (§3) |
| Sonde (v0.2) | potenza misurata come "porta aperta" per `h` | temperatura dell'acqua (mandata e ritorno) come seconda misura della carica; la potenza resta solo diagnostica (§3, §4.3) |
| Stanze veloci (v0.2) | limite di `1/k` da 3 a 1 h | 2 h, e `P` massimo da 10 a 20 °C/h; tolleranze legate alla fiducia, tratti con la curva fisica, identificazione per evento con termosifoni virtuali sempre simulati (§5.7) |
| Profilo `q` (v0.2) | — | appreso solo con `k` e `τ_rad` affidabili (§4.4) |
| Finestra aperta (v0.2) | soglia sulla deviazione dal modello | in più: perdite almeno raddoppiate e raffreddamento reale più rapido che a termosifoni spenti (§9.5) |

---

## 18. Terzo giro di progettazione (v0.2): discussione e misure

> **Nota (0.2.1)**: questo giro prendeva per buono un `1/k` di circa 2,5–3 h dichiarato per una
> stanza. Le misure viste dopo dicono altro: era il tempo con cui l'aria torna alla
> temperatura dei muri, visto da una sonda in aria (§20.2). Le correzioni per le stanze veloci
> restano, perché rendono la libreria più robusta.

Nasce dal confronto con un fork della libreria (stanza singola con contabilizzazione di
zona: mandata, ritorno, portata e potenza misurate) e dal benchmark su Mega. È
**implementato** e riportato nelle sezioni relative (§3, §4, §5, §7, §9, §11, §12, §14,
§15); qui restano la proposta, le alternative scartate e le misure che hanno guidato le
scelte. Dove questa sezione e le precedenti differiscono, valgono le precedenti.

Principio: le sonde di mandata e ritorno restano **facoltative**. Senza sonde la libreria
si comporta esattamente come in v0.1.

> **Stato**: tutto implementato e riportato nelle sezioni del documento e nel README.

### 18.1 Mandata e ritorno a regime (appresi)

Due valori di riferimento, `Tf_reg` e `Tr_reg`, imparati quando il circuito è a regime:

- condizione: riscaldamento realmente acceso (`heat_actual`, o il comando) da almeno
  20 min, entrambe le sonde valide, **mandata e ritorno** stabili (scarto < 0,25 °C dalla
  loro media degli ultimi ~5 min; il solo controllo sulla mandata faceva imparare un
  ritorno ancora in salita);
- aggiornamento: media mobile lenta (costante di circa 3 h di dati a regime), così una
  singola accensione disturbata dall'acqua sanitaria pesa poco;
- una volta appreso, i campioni con mandata più bassa di 5 °C rispetto a `Tf_reg` erano
  scartati come acqua sanitaria. **Sostituito nella 0.2.5** (§24.1): una caldaia abbassata di
  oltre 5 °C restava scambiata per acqua sanitaria per sempre;
- valori iniziali: `Tf_reg = t_flow_c` se impostato, altrimenti ignoto; `Tr_reg` ignoto.
  Finché sono ignoti valgono le regole di v0.1;
- fanno parte dell'export del modello (§18.7).

Usi: fine dell'impulso (§18.2), misura di `L` (§18.3), carica dei termosifoni misurata
(§18.4), mandata usata nella simulazione del futuro (§18.5).

### 18.2 Fine dell'impulso "scalda termosifoni" con le sonde

Oggi: stop quando `mandata − ritorno < pulse_dt_c` (15 °C), soglia fissa che dipende
dall'impianto. Proposta: stop quando il **ritorno ha fatto il 90 % della salita** verso
il valore di regime:

```text
(T_ret − T_ret0) / (Tr_reg − T_ret0) ≥ 0,9        T_ret0 = ritorno all'avvio dell'impulso
```

- Il ritorno caldo indica che l'acqua calda ha attraversato tutti i termosifoni.
- Se all'avvio il ritorno è già vicino al regime (termosifoni ancora caldi), l'impulso
  finisce subito.
- Finché `Tr_reg` non è appreso resta la regola di v0.1 (`pulse_dt_c`).
- La taratura di `h_cut` (§9.6) resta: la carica stimata nell'istante di fine impulso
  aggiorna `h_cut`, che continua a servire senza sonde.
- Il timeout di sicurezza resta 30 min.

### 18.3 Ritardo `L` misurato dalla mandata

Con le sonde, a ogni accensione da termosifoni freddi, `L` è il tempo dal comando ON
all'istante in cui la mandata ha fatto il 50 % della salita verso `Tf_reg`. La misura
entra nello stesso stimatore di oggi (media e dispersione, §5.1) con peso pieno, perché è
diretta. Comprende naturalmente i ritardi dell'acqua sanitaria. Senza sonde resta il
percorso "ombra" sulla temperatura della stanza.

### 18.4 Carica dei termosifoni misurata dall'acqua

**Perché la temperatura dell'acqua dice quanto calore va nella stanza.** Per EN 442 la
potenza ceduta da un termosifone dipende solo dalla differenza tra la temperatura media
dell'acqua al suo interno e quella della stanza:

```text
Φ = Φ_n · ((T_acqua − T) / ΔT_n)^1,3
```

`Φ_n` (potenza nominale a `ΔT_n`) dipende da superficie e modello dei termosifoni: è una
costante dell'impianto e finisce in `P`, che la libreria apprende. `h` è un rapporto
rispetto al regime, quindi le dimensioni dei termosifoni si semplificano: superficie,
numero di elementi e potenza installata non si configurano mai.

**Valvole termostatiche.** Se alcuni termosifoni della stanza hanno una valvola
termostatica che chiude, quel termosifone cede meno ma la temperatura al collettore
cambia solo in parte: `h_mis` sovrastima il calore ceduto finché la valvola resta chiusa.
Se le valvole chiudono spesso (impostate sotto il setpoint della libreria), anche `P`
appreso ne risente. Consiglio d'uso: valvole termostatiche tutte aperte, o impostate
sopra il setpoint, nella stanza governata dalla libreria.

Con la pompa in moto, la media di mandata e ritorno misurate al collettore approssima la
temperatura media dell'acqua nei termosifoni. Rapportata al valore di regime dà la
frazione della potenza di regime ceduta in quel momento, cioè proprio la carica `h`:

```text
T_m     = (T_flow + T_ret) / 2          T_m_reg = (Tf_reg + Tr_reg) / 2
h_mis   = clamp( ((T_m − T) / (T_m_reg − T))^1,3 , 0, 1 )
```

Con `φ(T)` riferito alla stessa acqua a regime (§18.5), `P·h_mis·φ(T)` è esattamente la
formula EN 442 con `P` = calore ceduto a regime con la stanza a 20 °C: nessun doppio
conteggio. Restano errori piccoli e costanti (dispersione dei tubi tra collettore e
termosifoni, media aritmetica invece di quella logaritmica) che finiscono in `P`.

È diverso dalla potenza misurata in centrale (`heat_power_w`): quella è il calore messo
nell'acqua (tubi, acqua da scaldare), va a zero a pompa ferma e durante l'acqua sanitaria
mentre i termosifoni continuano a cedere. Per questo `heat_power_w` non diventa
l'ingresso di `h` e resta come in v0.1 (stato reale del riscaldamento e diagnostica). Il
punto aperto "uso diretto della potenza misurata" (§16) è sostituito da questa sezione.

**Uso nel modello**:

- `h_mis` entra nel filtro di Kalman come **seconda misura** (aggiornamento scalare
  sequenziale, dopo quello sulla temperatura della stanza, rumore 0,08), non come
  sovrascrittura di `h`: resta coerente con `q` e con l'apprendimento. `h` resta in [0, 1].
- **Non durante il transitorio d'avvio**: finché `mandata − ritorno` supera 1,5 volte la
  differenza di regime (+2 °C) l'acqua calda sta ancora attraversando i termosifoni e la
  media al collettore li sopravvaluta. Nelle prove, senza questa condizione, le anomalie
  erano da 2 a 9 volte più frequenti.
- Valida solo con la pompa in moto da almeno 2 min. Si assume che la pompa giri quando
  il riscaldamento è realmente acceso (`heat_actual`, o il comando se è ignoto).
- A pompa ferma l'acqua al collettore ristagna e non rappresenta i termosifoni: nessuna
  misura. L'ultima misura valida fissa la carica allo spegnimento, poi `h` cala con
  `τ_rad` come in v0.1.
- Costo: una `powf` per `update`, nessuna nella simulazione.

**Acqua sanitaria, anche a metà di un'accensione.** Quando la caldaia passa all'acqua
sanitaria il circuito non riceve più calore: i termosifoni cedono solo quello che hanno,
come se fossero spenti, anche con il relè acceso. Il modello di v0.1 continuerebbe a
credere `h` in salita verso 1. Con le sonde:

- l'acqua che circola si raffredda, `h_mis` scende e il filtro porta `h` con sé (il
  modello spinge verso 1, la misura a ogni minuto lo riporta giù);
- la regolazione non sbaglia lo spegnimento: il picco previsto parte dalla carica vera;
- l'apprendimento non viene falsato: i tratti per `P` usano la carica corretta, i
  campioni di regime sono scartati (§18.1), `L` si misura solo all'avvio (§18.3);
- quando la caldaia torna sul circuito `h_mis` risale: nessun riconoscimento dedicato.

Limite: se la caldaia, durante l'acqua sanitaria, ferma la circolazione nel circuito dei
termosifoni (valvola deviatrice con la sola pompa della caldaia), le sonde leggono acqua
ferma e `h_mis` scende più lentamente del vero per quei 5–10 min. Nell'impianto di
riferimento il circuito di zona continua a circolare durante l'acqua sanitaria. Senza sonde, o in quel
caso, il programma principale può indicarlo con `heat_actual = 0` (riconoscimento
esterno, a sua cura).

### 18.5 Mandata usata per prevedere il futuro (correzione)

`φ(T)` corregge il calore dei termosifoni secondo la temperatura della stanza e ha
bisogno della temperatura dell'acqua **mentre i termosifoni scaldano**. La simulazione la
usa per prevedere le accensioni future (pre-accensione, spegnimento anticipato).

**Il problema di oggi.** La simulazione prende la mandata letta dalla sonda in quel
momento e la usa per tutto l'orizzonte. A riscaldamento spento la sonda legge l'acqua
ferma nei tubi, per esempio 35 °C invece di 60. La previsione del preriscaldo usa quindi
una mandata sbagliata. L'errore è moderato (circa 5–15 % sul calore previsto, perché
`φ` vale 1 con la stanza a 20 °C), ma è sistematico e colpisce proprio chi ha le sonde.

**La correzione.** Due temperature diverse per due usi diversi:

| Uso | Temperatura dell'acqua |
| :--- | :--- |
| Osservatore, istante attuale (§18.4) | mandata e ritorno misurati, solo a pompa in moto |
| Simulazione del futuro, `φ(T)` | media a regime `T_m_reg` se appresa; altrimenti `t_flow_c` come oggi; se nemmeno quella, `φ ≡ 1` |

Con le sonde `t_flow_c` non va più impostato a mano: il valore a regime si impara da solo.

### 18.6 Livelli senza pre-accensione (`nopre`)

Flag per livello: il cambio verso quel livello non viene mai anticipato, la regolazione
parte all'orario della fascia. Caso d'uso: fascia breve "al rientro" in cui non conviene
pagare il preriscaldo. Per avere comportamenti diversi in fasce diverse si crea un altro
livello con la stessa temperatura (ce ne sono 8).

- Il flag sta nel **programma**, non in `Config`, così viene esportato con i livelli.
- Testo: `L Rientro 17.5 nopre`. Le righe senza la parola restano valide (formato
  tollerante); `print_program` la scrive solo se attiva.
- `SMART_THERMAL_Level` riceve un byte `flags` (+8 byte di RAM per il programma).
- Vale per la pre-accensione predittiva e per quella fissa di BASIC; `get_preheat_start_in_min()`
  non annuncia pre-accensioni verso quel livello.

Implementazione:

- `SMART_THERMAL_LEVEL_NOPRE` (bit 0 di `flags`); API `set_level_flags()` /
  `get_level_flags()` (facade `setLevelFlags()` / `getLevelFlags()`).
- Una riga `L` descrive il livello per intero: `L Rientro 17.5` su un livello esistente
  **toglie** il flag; `L Rientro 17.5 nopre` lo mette. Così stampa e rilettura coincidono.
- `SMART_THERMAL_Program` passa alla versione 2 (campo `flags` nel livello, incluso nel
  CRC): un blob in memoria della v0.1 è rifiutato con `ERR_VERSION`. Il salvataggio
  portabile è quello di §12, che legge anche il formato 1.
- Vacanza, override e `OFF` non hanno flag: un cambio verso di loro si anticipa come prima.
- Test: lettura e stampa, riga sbagliata, binario 2 e 1, e comportamento (16 → 20 °C alle
  18:00: livello normale anticipato dalle 16:00, livello `nopre` mai anticipato e nessuna
  pre-accensione annunciata).

### 18.7 Formato binario 2

Il byte di formato passa da 1 a 2 per entrambi gli export:

- programma: un byte `flags` per livello (`SMART_THERMAL_PROGRAM_BIN_MAX` da 336 a 344);
- modello: `Tf_reg` e `Tr_reg` in più (float32 LE, `SMART_THERMAL_MODEL_BIN_SIZE` da 82
  a 90); nel testo, chiavi `Tf=` e `Tr=` nella riga `M`, `nan` se ignoti.

L'import accetta il formato 1 (livelli senza flag, `Tf_reg`/`Tr_reg` ignoti) e il 2, così
i dati salvati in EEPROM con v0.1 restano validi. L'export scrive sempre il 2.

### 18.8 Stanze veloci: limite di `1/k`, rilevamento e apprendimento

Punto delicato: tocca il cuore dell'apprendimento e il rilevamento delle finestre, cioè le
due difese che oggi tengono pulito il modello. Le modifiche vanno quindi fatte una alla
volta e misurate (criteri in fondo alla sezione).

#### Il problema, misurato

Scansione con il simulatore dei test (28 giorni, stessa casa di riferimento con la sola
costante della casa che scende; `P` aumentato per poter mantenere 21 °C):

| `1/k` vero | Arrivo medio / max (°C) | `1/k` appreso | Note |
| :--- | :--- | :--- | :--- |
| 18 h | 0,13 / 0,38 | 18,5 | |
| 12 h | 0,13 / 0,27 | 12,8 | |
| 8 h | 0,16 / 0,64 | 9,1 | |
| 6 h | 0,18 / 0,44 | 8,4 | appreso alto |
| 4 h | 0,13 / 0,41 | 8,2 | appreso molto alto, confidenza 54 % |
| 3 h | 0,40 / 0,83 | 25 (iniziale) | mai appreso; anomalie e finestre false |
| 2,5 h | 0,34 / 0,94 | 25 (iniziale) | come sopra |

Con anche `τ_rad` breve (11 min) e `P` alto, come nella stanza del fork, va peggio:
arrivo 1,29 / 4,46 °C, `1/k`, `P` e `τ_rad` mai appresi, stanza bloccata da anomalie o
finestre false per il **61 % del tempo**.

Fino a 4–5 h la regolazione regge perché `q` assorbe l'errore del modello, ma `1/k`
viene appreso sistematicamente alto: il modello è sbagliato anche dove il risultato
sembra buono. Sotto 3 h non si impara nulla. Per questo il solo abbassamento del limite
a 1 h non basta.

Il fork funziona perché parte da parametri stimati fuori dalla libreria e
inietta la fiducia a mano (`W k=4 P=3 tau=4 L=4`): conferma che la libreria, da sola, non
impara una stanza così.

#### Le cause, nel codice

1. **Soglie assolute di finestra e anomalia** (`detect()`): finestra se la pendenza
   misurata è sotto quella del modello di 3 °C/h (con calo ≥ 0,25 °C) per 3 min;
   anomalia se lo scarto supera 1,5–4,5 °C/h (più largo a bassa confidenza). Con il
   modello iniziale (`1/k` 25 h) una stanza da 2,5 h che si spegne con 15 °C di
   differenza dall'esterno scende a circa 6 °C/h contro gli 0,6 previsti: ogni
   spegnimento sembra una finestra o un'anomalia, e ogni anomalia blocca l'apprendimento
   per 60–120 min. Il modello non può correggersi perché le difese scattano proprio per
   l'errore da correggere: circolo vizioso.
2. **Tratti valutati con una retta** (`seg_close()`): la pendenza di un tratto di
   raffreddamento (45–120 min) è stimata con una regressione lineare e il tratto pesa
   `exp(−(rms/0,05)²)`, con `rms` lo scarto dalla retta. Il raffreddamento è
   esponenziale: la retta lo approssima bene solo se il tratto è breve rispetto a `1/k`.
   Su 60 min con 15 °C di differenza dall'esterno, lo scarto dalla retta è di pochi
   millesimi di grado con `1/k` = 18 h, ma di circa 0,07–0,1 °C con `1/k` = 2,5 h: il peso
   del tratto scende a 0,02–0,15. Più la stanza è veloce, più i
   suoi dati vengono scartati.
3. **Peso sullo scarto dal modello**: ogni stima pesa anche `exp(−(dev/sc)²)`, con `dev`
   lo scarto tra pendenza misurata e prevista e `sc` = 0,3–3,3 °C/h. Serve a ignorare i
   tratti disturbati, ma è in °C/h assoluti: in una stanza veloce anche un modello quasi
   giusto produce scarti di qualche °C/h.
4. **Tratti lunghi a termosifoni scarichi**: servono almeno 45 min con `h < 0,05`
   secondo il modello. Con `τ_rad` stimato più lungo del vero (25 contro 11 min) il
   modello crede i termosifoni carichi più a lungo, e in una stanza veloce che cicla
   spesso gli spegnimenti lunghi sono rari.

Le cause 2–4 spiegano anche il `1/k` appreso alto tra 4 e 8 h: passano soprattutto i
tratti più piatti, che sono quelli vicini all'equilibrio o con calore residuo dei
termosifoni non conteggiato.

#### Proposta 1: tolleranze legate alla fiducia nel modello

Il rilevamento confronta la stanza con il modello; se il modello è poco affidabile, la
tolleranza deve coprire l'errore che il modello può plausibilmente avere. Si aggiunge
alle soglie un termine di incertezza:

```text
u_k = (1 − c_k) · (T − Te_eff) · (1/1h − k)        incertezza sul raffreddamento
u_P = (1 − c_P) · (P_max − P) · h · φ(T)            incertezza sul riscaldamento
finestra:  e ≤ −(window_slope_c_h + u_k)
anomalia:  e < −(thr + u_k)   oppure   e > thr + u_P
```

`u_k` è la pendenza in più che avrebbe la stanza se la sua costante fosse la più breve
plausibile (1 h, §18.8) invece di quella stimata; `c_k` e `c_P` sono le confidenze dei
singoli parametri (§5.5). Esempio con 15 °C di differenza dall'esterno:

| Confidenza di `k` | Soglia finestra | Finestra vera (circa 35–40 °C/h) |
| :--- | :--- | :--- |
| 0 % | ≈ 17 °C/h | rilevata |
| 50 % | ≈ 10 °C/h | rilevata |
| 80 % | ≈ 6 °C/h | rilevata |
| 100 % | 3 °C/h (come oggi) | rilevata |

- A confidenza piena il comportamento è identico a v0.1: per la casa di riferimento non
  cambia nulla.
- Rischio: nei primi giorni una finestra piccola (vasistas) può sfuggire e sporcare un
  tratto. È accettabile: in quella fase il modello è comunque lontano dal vero, i pesi di
  §5.2 limitano l'effetto e l'oblio (`W_max`) lo cancella nel tempo.
- Costo: poche moltiplicazioni per `update`.

#### Proposta 2: tratti valutati con la curva fisica invece che con una retta

- **Stima in forma integrale**: per un tratto a riscaldamento spento,
  `k = (T_inizio − T_fine + ∫(q + P·h·φ) dt) / ∫(T − Te) dt`. Non assume che la
  temperatura scenda in linea retta, è esatta per l'esponenziale e usa il rumore della
  sonda solo agli estremi.
- **Qualità del tratto** dallo scarto tra la traiettoria misurata e quella simulata con
  il `k` stimato, non dallo scarto dalla retta.
- **Calore residuo dei termosifoni sottratto** invece di aspettare `h < 0,05`: tratti
  validi fino a `h < 0,3`, con peso decrescente al crescere di `h`. Con le sonde (§18.4)
  `h` è misurato e il tratto è affidabile anche subito dopo lo spegnimento.
- **Durata minima relativa**: almeno 20 min invece di 45, purché il calo sia di almeno
  0,3 °C (5 passi della sonda DS18B20).
- **Scarto dal modello relativo**: `sc` proporzionale alla pendenza prevista (circa
  `k·(T − Te)`), non in °C/h assoluti.
- Lo stesso schema vale per i tratti di riscaldamento (`P`), che in una stanza veloce
  curvano allo stesso modo.

#### Ordine e criteri di accettazione

1. Proposta 1 da sola, poi la scansione: vediamo quanto della stanza veloce si risolve.
2. Proposta 2, poi di nuovo la scansione.
3. Criteri, sulla scansione e sugli scenari di §15 e §18.10:
   - `1/k` appreso entro ±25 % del vero da 2,5 a 18 h;
   - arrivo medio ≤ 0,25 °C e massimo ≤ 0,6 °C in tutta la scansione;
   - nessuna finestra falsa; la finestra vera del giorno 9 rilevata entro 5 min come oggi;
   - scenari di riferimento di §15 invariati entro ±0,03 °C sull'arrivo medio.

Se la proposta 2 non dovesse rispettare i criteri, resta valida la proposta 1 e per le
stanze molto veloci si documenta l'uso dei valori iniziali (`init_house_tau_h` e simili),
come fa il fork.

#### Risultati delle proposte 1 e 2 e diagnosi

Implementate le proposte 1 e 2 (con il limite di `1/k` a 2 h), la scansione mostra:

- la stanza veloce non resta più bloccata (anomalie e finestre false quasi a zero) e
  `1/k` viene appreso anche sotto 3 h;
- tra 2 e 8 h `1/k` resta però appreso alto del 20–100 %, quindi i criteri non sono
  rispettati.

Tre correzioni emerse durante le prove, già nel codice:

- **Profilo degli apporti interni** (§4.4): impara solo quando `k` e `τ_rad` sono
  affidabili (confidenza ≥ 80 % e ≥ 50 %). Nelle stanze veloci imparava valori negativi
  fino a −0,9 °C/h nelle ore dopo un calo di setpoint: era l'errore del modello sul
  raffreddamento. Quelle ore uscivano dalle ore "tranquille" e `τ_rad` non veniva mai
  appreso.
- **Limite di `P` da 10 a 20 °C/h**: con `1/k` fino a 2 h il vecchio limite era
  incoerente. Una stanza da 2 h con 23 °C di differenza dall'esterno richiede
  `P` ≈ 12–16 °C/h.
- **Casa simulata della scansione**: termosifoni dimensionati per l'ora più fredda della
  prova (−2 °C), altrimenti parte degli arrivi in ritardo era un limite fisico della casa
  e non della libreria.

Prove con un parametro fissato al valore vero (28 giorni, `τ_rad` vero 35 min):

| `1/k` vero | Tutto libero: `1/k` / `τ_rad` | `k` fissato: `τ_rad` appreso | `τ_rad` fissato: `1/k` appreso |
| :--- | :--- | :--- | :--- |
| 18 h | 18,6 / 33,7 | 34,6 | 18,3 |
| 8 h | 9,7 / 24,2 | 34,9 | 8,9 |
| 6 h | 11,8 / 18,1 | 35,0 | 7,1 |
| 4 h | 6,9 / 15,1 | 34,8 | 4,5 |
| 3 h | 6,3 / 13,8 | 35,2 | 3,7 |
| 2 h | 3,6 / 25 | 36,4 | 2,7 |

- Il metodo a due finestre per `τ_rad` è corretto: con `k` giusto trova 35 min ovunque.
- Il problema è la **catena**: `k` sbagliato falsa `τ_rad` (le due finestre sottraggono le
  perdite calcolate con `k`); `τ_rad` sbagliato falsa `k` e `P` (calore residuo sottratto
  nei tratti). Ogni stima usa l'errore delle altre e il sistema converge su una soluzione
  coerente ma sbagliata: il rapporto `P/k` (temperatura a regime) è giusto, la velocità
  della stanza no.
- Imparare un parametro alla volta, usando gli altri come veri, funziona quando i loro
  effetti sono separati nel tempo (casa lenta). In una stanza veloce si sovrappongono
  negli stessi minuti.

#### Proposta 3: identificazione a freddo per evento

Stima **congiunta** di `k`, `P` e `τ_rad` su un campione di dati scelto perché lo stato
iniziale è noto.

**Il campione.** Un'accensione con **termosifoni freddi** (`h` < 0,1 dopo almeno 60 min di
spento), tipicamente il preriscaldo del mattino. All'inizio `h = 0`, quindi la carica dei
termosifoni si può simulare dal solo comando senza ereditare errori dell'osservatore. Nello
stesso campione ci sono la salita (`P`), la scarica dopo lo spegnimento (`τ_rad`) e il
raffreddamento finale (`k`). Il comando può accendersi e spegnersi più volte (regolazione):
la carica simulata segue qualunque sequenza.

**Durata.** Dall'accensione fino a 120 min dopo l'ultimo spegnimento, al massimo 5 h.
Valido con almeno 15 min di riscaldamento e 30 min di spento dopo.

**La stima.** Per 7 valori candidati di `τ_rad` (6, 10, 16, 25, 40, 64, 100 min) si simula
la carica `h_τ` dal comando (con il ritardo `L` appreso). Con `τ_rad` fissato la traiettoria
è lineare nelle incognite:

```text
T(t) − T(0) = −k·∫(T − Te) dt + P·∫h_τ·φ dt + q·t + a
```

e si risolve ai minimi quadrati (sistema 4×4). Si sceglie il `τ_rad` con l'errore più
basso, rifinito con una parabola sui due vicini (in scala logaritmica); `k` e `P` sono quelli
del candidato migliore. Nessuna stima usa i valori appresi degli altri parametri, tranne `L`.

**Peso del risultato.**

- qualità dell'adattamento: `exp(−(rms/0,05)²)`, come i tratti;
- separabilità: dall'incertezza di `k` e `P` nel sistema (varianza dei coefficienti). In una
  casa lenta, in poche ore le perdite si confondono con `q` e l'evento pesa poco su `k`:
  continuano a lavorare i tratti lunghi. In una stanza veloce l'evento diventa la fonte
  principale;
- nitidezza del minimo su `τ_rad`: se l'errore cambia poco tra i candidati, `τ_rad` pesa
  poco. Minimo sul primo o sull'ultimo candidato: `τ_rad` scartato;
- scarto se `q` stimato esce da [−2, 4] °C/h o se il sistema è mal condizionato.

**Cosa sostituisce.** Il metodo a due finestre per `τ_rad`, che dipende da `k`. I tratti di
raffreddamento e riscaldamento (proposta 2) restano: nelle case lente danno la maggior parte
dell'informazione su `k` e `P`.

**Sul Mega.** Nessun dato grezzo memorizzato: per ogni candidato si accumulano le somme dei
minimi quadrati, la carica simulata e il suo integrale. Nella versione finale (sotto: `q`
noto, sistema 3×3) circa 340 byte di RAM. Per ogni `update` sette esponenziali e qualche decina di moltiplicazioni; a
fine evento sette sistemi 4×4: nessun picco di tempo.

**Con le sonde** (§18.4): la carica misurata potrà sostituire la carica simulata, e `τ_rad`
diventa quasi una misura diretta.

**Rischio.** Un `q` costante nell'evento (cucina, persone) si confonde in parte con le
perdite: lo limitano la validazione di `q` e il peso di separabilità.

**Criteri**: quelli di questa sezione (sopra), più `τ_rad` appreso entro ±25 % nella
scansione.

#### Variante implementata: termosifoni virtuali sempre simulati

Con l'evento "da freddo" le stanze veloci non producevano quasi mai il campione richiesto
(termosifoni freddi dopo un'ora di spento): nella stanza da 3 h, 3 eventi validi in 21
giorni. La condizione serviva solo a conoscere la carica all'inizio dell'evento.

- **Sette termosifoni virtuali**, uno per candidato di `τ_rad`, sono simulati **sempre** dal
  comando reale (con il ritardo `L` medio appreso). Per ogni ipotesi la carica è nota in
  qualunque momento; l'incertezza sullo stato iniziale si esaurisce dopo circa 3 volte la
  costante più lunga: gli eventi iniziano solo dopo 5 h di simulazione continua (di nuovo
  dopo un salto di tempo).
- **Un evento inizia a ogni accensione** e si chiude alla prima accensione dopo uno
  spegnimento trascorsi almeno 90 min, oppure dopo 2 h di spento o 5 h in tutto. Valido con
  almeno 10 min di acceso e 20 min di spento.
- **`q` non è un'incognita**: si usa l'apporto previsto (profilo). Nelle prove, con `q`
  libero, in poche ore perdite e apporto costante si confondevano (`k` stimato tra 1/3 e
  1/37 nella casa da 18 h).
- **Peso di un evento** pari a un tratto buono (`ST_EV_GAIN` = 1). Con 3 gli accumulatori
  arrivavano al massimo, la memoria si accorciava e `1/k` oscillava di ±10 % da un giorno
  all'altro.
- Costo: 7 esponenziali per `update` sempre, circa 340 byte di stato (somme dei minimi
  quadrati 3×3 per candidato, cariche virtuali).
- Senza sonda esterna gli eventi usano la `T_ext` virtuale e aggiornano solo `P` e
  `τ_rad`: con la sola temperatura interna `τ_rad` torna appreso (33 min contro 35 veri;
  restava fermo a 25 prima di questa correzione).

**Correzione al rilevamento finestra.** Con un modello sbagliato ma con confidenza alta
(la confidenza misura i dati accumulati, non la qualità delle previsioni) ogni
raffreddamento di una stanza veloce sembrava una finestra: riscaldamento spento e arrivi a
−7/−8 °C. Ora una finestra deve almeno raddoppiare le perdite:

```text
finestra:  e ≤ −(window_slope_c_h + u_k + k·(T − Te))
```

Una finestra vera produce scarti di 30–40 °C/h, molto oltre. Nella casa di riferimento la
soglia passa da 3 a circa 3,8 °C/h; la finestra del giorno 9 è rilevata come prima.

In più la stanza deve **raffreddarsi davvero** più in fretta di quanto farebbe a
termosifoni spenti (`pendenza misurata ≤ −(window_slope_c_h + k·(T − Te))`), non solo
discostarsi dal modello. Caso trovato con i cambi di programma 15 → 20 °C in una stanza
veloce: se la caldaia parte in ritardo (acqua sanitaria), il modello si aspetta già molto
calore (`P` alto) e la stanza che non sale sembrava una finestra aperta; il riscaldamento si
spegneva e l'arrivo era a −4,5 °C. Un ritardo della caldaia non fa scendere la stanza più del
normale, una finestra sì. Provata anche una tolleranza sulle anomalie nei primi minuti dopo
l'accensione: peggiorava le stanze da 3–4 h con le sonde, scartata.

#### Risultati (28 giorni, `τ_rad` vero 35 min)

`1/k` appreso:

| `1/k` vero | v0.1 | Proposte 1+2 | **Senza sonde (finale)** | **Con sonde (finale)** |
| :--- | :--- | :--- | :--- | :--- |
| 18 h | 18,5 | 18,6 | **18,3** | – |
| 12 h | 12,8 | 12,5 | **12,2** | – |
| 8 h | 9,1 | 9,7 | **8,7** | **7,2** |
| 7 h | 8,1 | 10,8 | **7,4** | – |
| 6 h | 8,4 | 11,8 | **6,4** | **5,8** |
| 5 h | 6,6 | 7,6 | **6,2** | **5,1** |
| 4 h | 8,2 | 6,9 | 4,8 | **4,1** |
| 3 h | non appreso | 6,3 | 5,2 | **3,6** |
| 2,5 h | non appreso | 4,2 | 5,3 | 3,2 |
| 2 h | non appreso | 3,6 | 3,8 | 4,0 |

`τ_rad` appreso: 28–35 min senza sonde da 5 h in su; 31–38 min con le sonde da 3 h in su.
Errore all'arrivo, nel campo supportato: medio ≤ 0,15 °C, massimo ≤ 0,57 °C.

Scenari di riferimento (§15), arrivo medio / massimo:

| Scenario | v0.1 | v0.2 |
| :--- | :--- | :--- |
| Sonda esterna, 28 giorni | 0,10 / 0,23 | 0,12 / 0,33 |
| Inverno freddo | 0,12 / 0,26 | 0,10 / 0,24 |
| Vacanza a 16 °C | 0,09 / 0,31 | 0,11 / 0,36 |
| Solo temperatura interna | 0,23 / 0,43 | 0,15 / 0,38 |

Medie entro ±0,03 °C da v0.1 (criterio rispettato); i massimi salgono di 0,05–0,10 °C
nella casa di riferimento.

#### Campo supportato e limite del ritardo `L` senza sonde

> **Rivisto dopo la prima esecuzione del CI** (20/12/2026). Le misure sopra e il limite "3 h
> con le sonde" venivano da una sola traiettoria per caso, quella del seme 12345 su MSVC.
> Su Linux (glibc) 3 verifiche ai bordi fallivano. Ripetendo su Windows con 12 semi, i
> criteri passavano tutti solo con il seme originale. Mediane sui 12 semi (arrivo medio /
> massimo, `1/k` appreso / vero):
>
> | `1/k` | Senza sonde | Con le sonde |
> | :--- | :--- | :--- |
> | 6 h | 0,15 / 0,44, 1,06 | 0,15 / 0,52, 0,92 |
> | 5 h | 0,19 / 0,55, 1,14 | 0,18 / 0,56, 0,94 |
> | 4 h | 0,29 / 0,82, 1,24 | 0,23 / 0,70, 1,02 |
> | 3 h | 0,27 / 0,96, 1,50 | 0,20 / 0,56, 1,25 |
>
> Decisione: criteri sulla mediana di 8 semi più un limite sul caso peggiore (§5.7), campo
> supportato da 5 h con e senza sonde. Lo scopo è la casa calda all'ora impostata e la
> libreria deve funzionare senza sonde (§0).

- **Senza sonde**: criteri rispettati per `1/k` ≥ 5 h; tra 4 e 5 h la regolazione regge
  con parametri approssimati (+20 %).
- **Con le sonde di mandata e ritorno**: criteri rispettati per `1/k` ≥ 5 h, come senza.
  Fra 3 e 5 h `1/k` e `τ_rad` sono molto più precisi che senza sonde, ma l'arrivo massimo
  supera 0,6 °C: le sonde rendono la regolazione più robusta, non allargano il campo.
- **Sotto questi valori il collo di bottiglia è `L`.** Senza sonde il ritardo si stima dal
  percorso "ombra" della temperatura della stanza, che usa `k` e `τ_rad`: viene appreso
  1–3 min troppo alto. In una stanza che si riaccende ogni 15–20 min quell'errore pesa: il
  modello crede che il calore arrivi più tardi e la stima congiunta compensa con
  termosifoni più "veloci". Con `L` fissato al valore vero i criteri sono rispettati fino a
  3 h anche senza sonde. Il caso è considerato al limite: non si va oltre, chi ha una
  stanza così veloce usa le sonde (`L` misurato, §18.3).
- **Stanze molto veloci, anche con le sonde** (`1/k` ≤ 3 h): i cicli di regolazione sono
  troppo brevi per arrivare a regime, il ritorno di regime (§18.1) non viene appreso e la
  carica misurata (§18.4) non entra in funzione. Inoltre un modello ancora sbagliato ma con
  confidenza alta fa scattare spesso le anomalie, che sospendono l'apprendimento: la
  regolazione resta accettabile (arrivo 0,2–0,3 °C medio) ma i parametri restano
  approssimati.
- Il limite di 2 h di §18.8 resta: sotto, nessuno dei metodi è affidabile.

Le scansioni sono nei test nativi (`test_sweeps()`), con i criteri come verifiche nel campo
supportato, su 8 semi (§5.7).

#### Limite inferiore di `1/k`: 2 h (fisso)

Il limite è solo di plausibilità: sotto quel valore è più probabile una sonda vicina a un
termosifone che una stanza così veloce. Non configurabile. Serve anche come riferimento
per `u_k` della proposta 1. Fissato a 2 h in questa fase (invece di 1 h): costante unica
`SMART_THERMAL_HOUSE_TAU_MIN_H`, con `SMART_THERMAL_POWER_MAX_C_H` = 20 °C/h.

### 18.9 Valutato ed escluso

| Proposta del fork | Motivo dell'esclusione |
| :--- | :--- |
| Nodo massa (aria + muri/arredi, due costanti di tempo) | vedi sotto (§18.9.1) |
| Contorni multipli (soffitta, tetto, pavimento) con quote | il contributo di un contorno interno che oscilla di pochi gradi è nel rumore e lo assorbe `q`; quote non identificabili con i dati di una stagione |
| Sole sul sensore (finestra oraria, soglie di pendenza) | irraggiamento e inclinazione cambiano con la stagione: soglie fisse tarate su pochi giorni; si risolve schermando o spostando la sonda |
| Ingresso di luminosità | come sopra |
| Potenza misurata come ingresso di `h` | vedi §18.4 |
| `water_cool_k` (raffreddamento dei termosifoni a pompa ferma) | coperto da `τ_rad`, già appreso |
| `P` normalizzato sulla potenza misurata con accensioni brevi | la potenza in centrale non è quella ceduta alla stanza; le accensioni brevi dipendono dalla dinamica molto veloce di quella stanza, `P` si impara comunque dai preriscaldi (e §18.8, proposta 2) |
| Blocco del rilevamento finestra per 30 min dopo un riavvio | i test di riavvio (durante il preriscaldo e a termosifoni caldi, con modello e programma ripristinati dall'export) non mostrano finestre false: non serve |

#### 18.9.1 Nodo massa: quando servirebbe davvero

Una stanza reale ha una parte "leggera" (aria, arredi, rivestimenti), che segue i
termosifoni in fretta, e una parte "pesante" (muri, solai), lenta. La libreria la tratta
come un unico nodo. La domanda è quando questa semplificazione smette di funzionare.

Scansione con il simulatore dei test: case a due nodi, tutte con lo stesso comportamento
complessivo della casa di riferimento (`1/k` ≈ 18 h, `P` ≈ 3,2 °C/h sull'intera stanza),
sonda nella parte leggera (caso peggiore). Variano la quota di capacità della parte
leggera e il suo tempo di scambio con la parte pesante. Errore all'arrivo medio / max (°C):

| Tempo di scambio | Parte leggera 50 % | 25 % | 10 % |
| :--- | :--- | :--- | :--- |
| 10 min | 0,14 / 0,30 | 0,09 / 0,19 | 0,08 / 0,22 |
| 20 min | 0,11 / 0,41 | 0,13 / 0,53 | 0,32 / 1,20 |
| 60 min | 0,12 / 0,38 | 0,30 / 0,84 | 1,26 / 4,23 |
| 120 min | 0,13 / 0,45 | 0,17 / 0,95, overshoot 0,63 | 1,50 / 2,36, overshoot 1,87 |

- **Il limite non si esprime in `1/k`**: tutte le case della tabella hanno `1/k` ≈ 18 h.
  Il modello a un nodo smette di funzionare quando la parte leggera è piccola (≤ 25 %)
  **e** scambia lentamente con quella pesante, in tempi confrontabili o superiori a
  `τ_rad` (≥ 60 min con `τ_rad` = 35 min). Altrove la libreria assorbe la seconda
  costante in `τ_rad` e `1/k` (es. 25 %, 20 min: appresi `τ_rad` 9 min e `1/k` 17 h).
- **Nelle case reali quella zona è improbabile**: l'aria scambia con le superfici della
  stanza in uno o due minuti, quindi la parte leggera effettiva (aria, arredi,
  rivestimenti) scambia in circa 10–30 min, cioè nella zona sicura.
- **La posizione della sonda sposta ancora verso la zona sicura**: contro un muro
  interno, lontano da termosifoni e pareti esterne, misura una temperatura vicina a
  quella della parte pesante.
- **Non è un caso solo teorico** (0.2.1): in una stanza misurata con la sonda in aria la parte
  leggera scambia con quella pesante in 2–3 ore, fuori dalla zona sicura (§20.2). I due punti
  sopra valgono per una sonda posata su un muro interno.
- **Cappotto interno**: la parte pesante dietro l'isolante è collegata lentamente ma sta
  "fuori" dalla stanza, come un contorno. Il caso diventa una stanza a un nodo con `1/k`
  basso: è il problema di §18.8, non quello del nodo massa.
- Anche nei casi limite della tabella compaiono migliaia di minuti di anomalie false: la
  proposta 1 di §18.8 li riduce senza aggiungere un nodo.
- Un nodo in più costerebbe parametri non identificabili (il fork stesso trova quote
  nulle), RAM e una seconda variabile nella simulazione (tempo sul Mega).

### 18.10 Verifiche e test

1. **Casa veloce**: scenario con `1/k` 2,5 h, `τ_rad` 11 min, `P` 9 (già nei test, solo
   stampa); più la scansione di `1/k` da 18 a 2,5 h, con i criteri di §18.8.
2. **Casa a due costanti di tempo** (aria + massa) **solo nel simulatore dei test**: la
   libreria resta a una costante; scenario nei test e scansione di §18.9.1, che non deve
   peggiorare.
3. **Riavvio a metà giornata** (fatto): nessuna finestra falsa dopo un riavvio durante il
   preriscaldo o a termosifoni caldi. Nessuna modifica necessaria (§18.9).
4. **Sonde simulate**: mandata e ritorno con priorità all'acqua sanitaria casuale,
   anche a metà di un'accensione;
   verificare `Tf_reg`/`Tr_reg`, `L` misurato, fine impulso al 90 %, `P` e `τ_rad` non
   falsati.
5. **`nopre`** e **import del formato 1** (fatto, §18.6 e §18.7).
6. **Cambi di programma ampi** (fatto): livello basso 15 °C e comfort 20 °C (salto di 5 °C)
   in case lente e veloci, con e senza sonde, 28 giorni. Arrivo medio / massimo, overshoot:

   | Stanza | Arrivo | Overshoot | Finestre false |
   | :--- | :--- | :--- | :--- |
   | `1/k` 18 h | 0,12 / 0,31 | 0,32 | 0 |
   | `1/k` 8 h | 0,17 / 0,51 | 0,18 | 0 |
   | `1/k` 5 h | 0,20 / 0,66 | 0,22 | 0 |
   | `1/k` 5 h, sonde | 0,16 / 0,49 | 0,20 | 0 |
   | `1/k` 3 h, sonde | 0,24 / 0,76 | 0,47 | 0 |
   | `1/k` 3 h | 0,37 / 1,00 | 0,37 | 0 |
   | `1/k` 2,5 h, `τ_rad` 11, sonde | 0,42 / 1,29 | 0,34 | 0 |
   | `1/k` 2,5 h, `τ_rad` 11 | 0,49 / 1,31 | 0,30 | 0 |

   Dentro il campo supportato i criteri sono rispettati; ai bordi (5 h senza sonde, 3 h
   con) un salto di 5 °C nei giorni più freddi arriva fino a 0,7–0,8 °C in ritardo: il
   modello, ancora un po' ottimista sulle perdite, parte tardi. Questi due casi sono
   riportati ma non verificati nei test. Dalla revisione dei criteri (§5.7) le verifiche
   (18 h, 8 h, 5 h con le sonde) girano su 8 semi: mediana entro i criteri, caso peggiore
   arrivo massimo ≤ 1,0 °C. Sui 12 semi della prova, 5 h senza sonde ha mediana 0,63 °C di
   massimo: resta riportato.
7. **CI su Linux** (fatto, `.github/workflows/native-tests.yml`): job su `ubuntu-latest`.
   - core con g++ `-Wall -Wextra -Wconversion -Wsign-conversion -Werror`, anche con
     `SMART_THERMAL_NO_TEXT`;
   - test nativi con `-Wall -Wextra -Werror` (codice di prova per PC: senza le regole di
     conversione del core), eseguiti;
   - le due copie di `bench_sim.h` confrontate e il riferimento PC del benchmark generato.

   Su Linux `unsigned long` è a 64 bit: `uint32_t + 59UL` assegnato a `uint32_t` dà un
   avviso invisibile su AVR, ESP e Windows. Nel core i letterali `UL` sono diventati
   `static_cast<uint32_t>(n)` (`0U` per lo zero), uguali su tutte le piattaforme. Sul PC
   di sviluppo non c'è un compilatore Linux: la prima esecuzione su GitHub è la verifica.

### 18.11 Costo sul Mega (misurato)

| | v0.1 | v0.2 (sonde, proposte 1–3) |
| :--- | :--- | :--- |
| Oggetto `smart_thermal_room` | 925 byte | 1300 byte |
| Sketch `Benchmark`, RAM | 1589 byte | 2012 byte |
| Sketch `Benchmark`, flash | 45 KB | 53,3 KB |
| Sketch `SimulatedRoom`, RAM / flash | 1,3 KB / 38 KB | 1,8 KB / 50,6 KB |

Per `update`: sette esponenziali per i termosifoni virtuali, una `powf` per la carica
misurata (solo con le sonde), poche decine di moltiplicazioni per gli eventi; a fine evento
sette sistemi 3×3. La simulazione per il preriscaldo non cambia, quindi i picchi misurati in
§16 restano il caso peggiore. Da rimisurare sul Mega con il `Benchmark`.

### 18.12 Decisioni confermate

1. Fine impulso sul **ritorno** al 90 % della salita (§18.2).
2. `L` misurato al **50 %** della salita della mandata (§18.3); soglia da ricontrollare
   con il test 4 di §18.10.
3. Pompa in moto quando il riscaldamento è realmente acceso (§18.4).
4. Formato binario 2 per entrambi gli export, con lettura del formato 1 (§18.7).

### 18.13 Approvazioni

1. ~~§18.8, proposte 1 e 2~~: approvate e implementate.
2. ~~§18.9.1: nodo massa escluso~~: approvato.
3. ~~§18.8, proposta 3~~: implementata nella variante a simulazione continua; campo
   supportato e limite di `L` documentati.

---

## 19. Quarto giro (0.2.0): prima prova su un impianto

Difetti emersi usando la 0.1.0 su un impianto. I registri non stanno in questo repository, che
è pubblico: qui ci sono solo le conclusioni, e i test usano case simulate.

### 19.1 Difetti trovati

1. **Accensioni brevi in regolazione**: da spento si accendeva con la temperatura (in
   `BASIC` `T ≤ S − 0,1`, in `FULL` la `T` prevista a `L`), da acceso si spegneva con il
   picco. Con i termosifoni carichi e la stanza appena sotto la soglia valevano entrambe:
   molte accensioni duravano 1–2 minuti.
2. **Pre-accensione senza margine**: cominciava con `T < G` e finiva con `T ≥ G`; ogni passo
   della sonda accendeva o spegneva.
3. **Fine fascia**: lo stesso confronto `predict_T_at(fine) ≥ S − margine` fermava e
   impediva di ripartire; in una casa lenta la previsione resta per ore vicino alla soglia
   e il rumore della sonda, attraverso `q`, la fa oscillare (in simulazione quasi
   tutte le accensioni brevi della casa lenta finivano così).
4. **Obiettivo mai raggiunto**: il veto di fine fascia agiva anche prima che la stanza fosse
   arrivata al setpoint; in una fascia breve la stanza si fermava vicino a
   `S − 0,5`, e lo stesso con un override di un'ora.
5. Falsa finestra con la sonda tenuta in mano (salita di 1 °C in 3 minuti e ritorno):
   **non si interviene nella libreria**. È un "salto impossibile" che il programma deve
   scartare (§3); così spariscono anche gli effetti collaterali (`q` a +3,2 °C/h, picco
   previsto a 23 °C).

### 19.2 Decisioni

- Principio unico: stessa previsione per accendere e spegnere, soglie diverse per stato
  dell'uscita, nessun divieto memorizzato (§6.2). Regola del picco previsto: sotto l'obiettivo, con i
  termosifoni caldi e un picco previsto oltre l'obiettivo, la caldaia non si accende; vale
  in `BASIC` e in `FULL`.
- Rete di sicurezza sul divieto: non vale con la stanza più di 0,3 °C sotto il setpoint.
- Fine fascia solo dopo aver raggiunto `S − 0,1` con il setpoint attuale, con isteresi.
- Pre-accensione: parte sotto `G − 0,1`; in `FULL` finisce anche quando il calore residuo
  basta ad arrivare a `G` per l'ora del cambio.
- Tempi minimi a 0 di default; i test contano le accensioni brevi.
- Livelli al posto delle temperature nelle API (§8).

### 19.3 Proposta di partenza e misure

Prima patch proposta (modifiche 1–4 senza `δ`, rete di sicurezza e fine
della pre-accensione), simulazione con 4 sequenze casuali, 50 giorni utili, modo `FULL`
(accensioni brevi = fino a 3 minuti, al giorno):

| Casa (`1/k`, `P`, `τ`) | 0.1.0 | patch |
| :--- | :--- | :--- |
| lenta (50 h; 1,3; 26) | 10,2 accensioni, 5,3 brevi, 26 % del tempo sotto `S − 0,3` | 4,3 accensioni, 0,6 brevi, 14 % |
| riferimento (18 h; 3,2; 35) | 13,2, 3,4 brevi, 16 % | 10,4, 1,2 brevi, 13 % |
| media (30 h; 2,0; 25) | 11,4, 4,3 brevi, 23 % | 6,6, 0,8 brevi, 17 % |

Le ore di caldaia non aumentano. Con la patch falliscono 2 dei 212 controlli nativi: la
stanza veloce con le sonde nel salto 15 → 20 °C (arrivo massimo 0,66 su 0,60), per la sola
regola del picco all'accensione. Da capire prima di toccare i limiti (§19.4).

### 19.4 Implementazione e verifiche

Il motivo dei 2 fallimenti della prima patch era un difetto già presente nella 0.1.0, nel
passaggio fra regolazione e pre-accensione: la regolazione spegneva per un minuto (picco
oltre la soglia) e la pre-accensione partiva al minuto dopo; ogni riaccensione costa di
nuovo il ritardo della caldaia (nella casa simulata a volte anche l'acqua sanitaria) e la
stanza non recuperava più. Il divieto sul picco rendeva il caso più frequente. Corretto
chiedendo alla pre-accensione, a caldaia accesa, "se spengo e riaccendo arrivo in tempo?"
(§6.2 punto 5). Con il conteggio delle accensioni brevi nei test sono emerse altre due
cause, corrette: la pre-accensione negli ultimi minuti prima del cambio, quando il calore
arriverebbe dopo il cambio, e la rete di sicurezza che scattava a inizio fascia (§6.2
punto 6).

Resta un caso al bordo del campo supportato: stanza da 5 h con le sonde, salto da 15 a
20 °C, arrivo massimo mediano 0,62 °C (limite 0,60; 0,55 con la 0.1.0). Con il nuovo ritmo
dei cicli quella stanza impara una `P` un po' più alta del vero (fino a +6 %) e nelle
mattine più fredde la pre-accensione parte qualche minuto tardi. Il caso è caotico (con
`δ` 0 o 0,1 la stessa verifica passa, 0,59 e 0,53). Decisione: **solo riportato**, come il
salto da 15 a 20 °C nella stanza da 5 h senza sonde; sulle fasce normali il campo resta da
5 h.

Risultati (test nativi, mediana di 8 semi; accensioni brevi = fino a 3 minuti):

| Casa | Accensioni brevi/giorno, 0.1.0 → 0.2.0 | Arrivo medio/max, 0.1.0 → 0.2.0 |
| :--- | :--- | :--- |
| lenta (50 h; 1,3; 26) | 0,68 → 0 | 0,06/0,15 → 0,02/0,12 |
| media (30 h; 2,0; 25) | 0,39 → 0 | 0,08/0,18 → 0,02/0,14 |
| riferimento (18 h; 3,2; 35) | 2,39 → 0 | 0,11/0,32 → 0,04/0,24 |
| 5 h senza sonde | 2,32 → 0 | 0,18/0,53 → 0,08/0,46 |
| giornata fuori, rientro a 21 °C | 1,82 → 0 | 0,11/0,31 → 0,04/0,26 |
| 18 h, acqua sanitaria anche a metà accensione | 1,29 → 0 | 0,16/0,46 → 0,08/0,53 (peggiore 0,63 → 0,86) |
| 5 h con sonde, salto 15 → 20 °C | 1,46 → 0,04 | 0,17/0,55 → 0,18/0,62 (riportato) |

L'arrivo medio migliora quasi ovunque soprattutto per la fine anticipata della
pre-accensione in `FULL`: la casa arriva all'obiettivo senza superarlo. L'unico
peggioramento è l'arrivo massimo con l'acqua sanitaria a metà accensione, dentro i
criteri. Fascia di 90 minuti nella casa lenta e override di un'ora: raggiunti o scaldati
fino alla fine in tutti i semi (con la 0.1.0 fino a 15 fasce mai raggiunte). Modello
sbagliato e bloccato (`P` doppia, apprendimento spento): stanza sotto `S − 0,3` con la
caldaia spenta al massimo 19 minuti di fila. Con il core 0.1.0 i test nuovi danno 20
verifiche fallite (accensioni brevi e fasce mai raggiunte).

Benchmark sul Mega (26/12/2026, 28 + 2 giorni, 39 minuti): `update()` in media 50 ms
(42 con la 0.1.0: la regola del picco aggiunge una `simulate()` nei minuti in cui da spento
si vorrebbe accendere), picchi 0,56 s e 1,03 s con orizzonte di 24 h (invariati), RAM libera
minima 5,1 KB (5,2), Benchmark 2084 byte di RAM e 56,8 KB di flash. Errore all'arrivo dal
giorno 3: medio 0,04 °C, massimo 0,32 (0,14 e 0,33 con la 0.1.0). Modello finale identico al
PC a meno dell'ultima cifra (`1/k` 18,58 h, `P` 3,149, `τ` 32,92 contro 32,93 min, `L`
4,68). Controllo del disassemblato sulle build per Mega degli esempi: nessuna occorrenza.

---

## 20. Pre-accensione continua, campo supportato e controllo della sonda (0.2.1)

### 20.1 Pausa della caldaia a inizio fascia

Difetto emerso usando la 0.2.0. La fine anticipata della pre-accensione, aggiunta nella 0.2.0,
guardava solo `G = S − margine`: la caldaia si spegneva qualche minuto prima della fascia, la
stanza arrivava a `G` come previsto, ma al cambio il setpoint diventava `S`, il calore
residuo non bastava e la regolazione riaccendeva. Un'accensione in più e la stanza ferma per
circa 25 minuti, senza risparmio.

Decisione: due modi distinti in configurazione, `preheat_end_mode`, con **continuo** come
default e il comportamento della 0.2.0 ancora disponibile come **anticipato** (§6.2, §9.1).
Chi aggiorna dalla 0.2.0 senza toccare la configurazione passa al modo continuo.

Test nativi, 8 semi, 192 inizi di fascia per riga (arrivo: scarto assoluto da
`S − margine`, mediana del medio / massimo):

| Casa (`1/k`; `P`; `τ`) | Modo | Pause | Ore di caldaia al giorno | Arrivo |
| :--- | :--- | :--- | :--- | :--- |
| lenta (50 h; 1,3; 26) | anticipato | 155 | 5,65 | 0,02 / 0,12 |
| | continuo | 0 | 5,56 | 0,08 / 0,18 |
| media (30 h; 2,0; 25) | anticipato | 164 | 6,41 | 0,02 / 0,14 |
| | continuo | 0 | 6,32 | 0,09 / 0,24 |
| riferimento (18 h; 3,2; 35) | anticipato | 141 | 7,15 | 0,04 / 0,24 |
| | continuo | 9 | 7,08 | 0,12 / 0,28 |

- Lo scarto medio all'arrivo sale perché la stanza arriva un po' **sopra** `S − margine`,
  verso `S`: è l'effetto voluto, non un ritardo.
- Le pause rimaste nella casa di riferimento sono casi al limite: il picco previsto passa
  appena la soglia, si spegne pochi minuti prima del cambio e la previsione cala di 0,05 °C
  o più.
- Con una `P` creduta 0,7 volte il vero (simulazione a parte) il modo
  continuo non spreca: ore di caldaia uguali o minori e meno tempo sotto il setpoint.
  Limitarlo agli ultimi minuti prima del cambio era peggio.
- **Effetto sull'apprendimento**: con meno pause ci sono meno raffreddamenti da cui
  imparare. Si vede solo nelle stanze molto veloci: a 5 h senza sonde `1/k` appreso passa da
  6,0–6,1 h a 6,2–6,5 h. Da 8 h in su la differenza è trascurabile.

Insieme: ogni modifica del programma (`set_level`, `set_day`, `copy_day`, `clear_day`)
annulla la pre-accensione in corso, come già facevano `parse_line` e `set_program`: con il
modo continuo la pre-accensione dura di più e non deve inseguire un obiettivo vecchio.

### 20.2 Quanto vale davvero `1/k`

`1/k` è la costante di tempo con cui la stanza, a riscaldamento spento e senza apporti, tende
alla temperatura esterna: `T(t) = T_ext + (T_0 − T_ext)·e^(−k·t)`.

**Case vere, in inverno:** oltre 10.000 case con termostato connesso (Canada e USA) in
maggioranza 15–55 h; Regno Unito, mediana 30,6 h dai consumi e 44,4 h su 742 case con
temperatura interna misurata; singole case svedesi 27, 34 e 53 h. Fonti:
<https://surface.syr.edu/ibpc/2018/posters/17>, <https://arxiv.org/html/2405.10450v1>,
<https://liu.diva-portal.org/smash/get/diva2:893577/FULLTEXT01.pdf> (la prima e la terza lette
solo in sintesi). Riguardano case intere; una stanza singola può stare un po' più in basso.

**Il caso del fork.** I circa 3 h dichiarati hanno portato a lavorare sulle stanze veloci
(§18.8). I raffreddamenti notturni misurati in quella stanza danno invece circa 40–60 h verso
l'esterno a notte inoltrata, e meno nelle prime ore. Se si lascia libera la temperatura finale
esce una costante di poche ore, ma verso la temperatura dei muri: la sonda è in aria e vede due
velocità.

Stanze simulate con quello schema: la libreria impara `1/k` fra 25 e 36 h e arriva nei criteri
(medio ≤ 0,19 °C, massimo ≤ 0,42), senza false finestre. Restano le anomalie e le pause del
punto aperto 8 (§16).

**Decisioni:** campo supportato da 10 h (§5.7), limite interno di apprendimento invariato,
controllo della sonda (§11.1).

---

## 21. Finestra aperta rilevata prima (0.2.2)

**Problema.** La pendenza su 8 minuti diluisce un calo improvviso, poi servono 3 conferme: una
finestra spalancata veniva riconosciuta dopo 4–7 minuti, spesso quando si stava già chiudendo,
con la caldaia accesa per tutto il ricambio d'aria.

**Soluzione.** Una regola rapida sul calo degli ultimi 3 minuti accanto a quella lenta (§9.5).
Nessun parametro nuovo: usa `window_drop_c`.

**Alternative provate** (112 giorni simulati per combinazione; 5 stanze, 3 livelli di rumore,
con e senza acqua sanitaria: circa 3.400 giorni):

| Calo sui 3 minuti | Falsi allarmi simulati | Esito |
| :--- | :--- | :--- |
| rispetto a una lettura, soglia più bassa di mezzo passo | circa 190 | scartata |
| rispetto a una lettura | 3 | scartata: su una sonda rumorosa vera i rilevamenti passavano da 28 a 211 |
| rispetto al minimo precedente | 0 | 76 sulla stessa sonda |
| **minimo precedente e nessuna risalita** | **0** | scelta: 55 sulla stessa sonda |

Quasi tutti quelli in più cadono a fine estate, quando le finestre possono essere davvero
aperte. Nei mesi freddi si ritrovano gli stessi 12 episodi della regola lenta, quasi tutti 1–5
minuti prima, più altri 4 su circa 24 giorni: non si sa se fossero finestre.

**Ritardo** (test nativi: 9 aperture per riga in tre momenti del giorno, rumore 0,02 °C;
perdita in più della finestra aperta):

| Stanza | 2,0 1/h | 0,8 1/h |
| :--- | :--- | :--- |
| 50 h | 2,0 min | 2,1 min |
| 18 h | 1,8 min | 2,3 min |
| 10 h | 1,7 min | 2,6 min |

Con la sola regola lenta: 4–6 min. Con una finestra socchiusa (0,4 1/h) il guadagno è minore
(circa 3–9 min invece di 6–10); sotto resta la regola lenta, che può non accorgersene.

**Limiti.** Con il modello non ancora affidabile `u_k` alza la soglia: nei primi giorni la regola
rapida scatta meno. Con letture mancanti negli ultimi 4 minuti e mezzo vale solo quella lenta. La
sonda scaldata con una mano resta un falso allarme: è un salto impossibile, da scartare nel
programma (§3). Per la fine della finestra vedi §22.

---

## 22. Fine della finestra aperta (0.2.3)

**Problema.** Con l'apertura rilevata prima la pausa si è allungata: la fine usava solo la
pendenza su 8 minuti, che resta negativa per minuti dopo la chiusura. In campo la ripresa
arrivava 8–9 minuti dopo il minimo di temperatura.

**Il caso limite.** Una finestra ancora aperta può sembrare chiusa se il vento cala. Prova: finestra
aperta 25 minuti con raffiche e pause, 5 stanze simulate, 120 aperture, minuti con la caldaia
accesa a finestra aperta (su 2.095):

| Regola di fine | Caldaia accesa a finestra aperta |
| :--- | :--- |
| 0.2.2: solo recupero, poi 10 minuti di blocco | 158 min |
| in più la risalita di 0,15 °C in 3 minuti | 249 min |
| come sopra, con il periodo di prova dopo ogni fine | 151 min |
| **come sopra, e almeno un quarto del calo recuperato** | **103 min** |

La sola regola rapida avrebbe scaldato di più a finestra aperta. Il periodo di prova corregge
anche un difetto che c'era già: il blocco di 10 minuti impediva di accorgersi di una fine
sbagliata.

**Effetto dopo una chiusura vera.** Aria che risale in fretta: pausa più corta di 2 minuti in media
dopo aperture di 8 minuti, fino a 6 nei casi più netti. Stanza che risale piano o per niente:
invariata, vale la regola di recupero. Con vento costante la pausa non si allunga mai; con raffiche
fino alla chiusura può durare circa un minuto in più.

**Limiti.** Una pausa del vento più lunga di 3 minuti fa ancora ripartire la caldaia, finché la
temperatura non torna a scendere. Per il programma una riapertura è un nuovo ingresso in
`WINDOW`: gli avvisi vanno raggruppati, per esempio ignorando quelli entro 10 minuti.

---

## 23. Fine dell'impulso con il ritorno a regime ignoto (0.2.4)

**Problema.** Finché `Tr_reg` non è appreso, l'impulso finiva quando `mandata − ritorno` scendeva
sotto 15 °C dopo essere stata sopra. La regola presumeva tubi freddi all'avvio. Con acqua tiepida
rimasta nella mandata la differenza era già alta e il solo mescolamento la annullava: impulso
finito in 1–2 minuti a termosifoni freddi. La stessa condizione tarava `h_cut`, che si dimezzava.

**Casistica.** Otto avvii simulati (`test_pulse_starts()`), circuito semplice con mandata a 60 °C,
termosifoni con `τ` = 25 min, `Tr_reg` ignoto. Durata in minuti; `h_cut` di partenza 0,33;
in grassetto i risultati sbagliati:

| Avvio | 0.2.3 | Risalita di 10 °C | Minimo 5 min | Minimo 10 min | **0.2.4** |
| :--- | :--- | :--- | :--- | :--- | :--- |
| tubi tiepidi dall'accensione precedente | **1** | 16 | **5** | 16 | 16 |
| come sopra, caldaia che parte dopo 8 min | **1** | 22 | **5** | 22 | 22 |
| a freddo | 17 | 17 | 17 | 17 | 17 |
| a freddo, caldaia che parte dopo 12 min | 26 | 26 | 26 | 26 | 26 |
| chiesto dopo 3 min di accensione | 17 | 17 | 17 | 17 | 17 |
| chiesto dopo 12 min di accensione | **1** | **30** | 5 | 10 | 9 |
| circuito ancora caldo (40 min accesa, 4 di pausa) | **30** | **30** | **30** | **30** | 1 |
| acqua sanitaria dal minuto 9 al 17 | **10** | **10** | **10** | **10** | 27 |

Nell'ultimo caso le versioni sbagliate finivano con i termosifoni quasi freddi e portavano `h_cut`
a 0,18. Nel circuito caldo 30 minuti sono il limite di sicurezza.

**Scelte.**

- *Risalita della mandata dal minimo*, la prima correzione considerata: da sola fa scaldare fino al
  timeout se l'impulso è chiesto ad accensione avviata, e non vede l'acqua sanitaria.
- *Durata minima*: scartata. 5 minuti non bastano se la caldaia è lenta; 10 bastano solo perché
  intanto la mandata risale. Non corregge la taratura e scalda per niente un circuito già caldo.
  Il tempo dice quanto si è aspettato, la mandata dice se è arrivata acqua calda.
- *Quella adottata* (§9.6) usa solo le temperature e segue la regola del §0: nel dubbio non si
  scalda fino al timeout.

**Limiti.** Se la caldaia non parte affatto l'impulso dura fino a `pulse_timeout_min`. Con una
partenza molto in ritardo la durata è giusta ma `h_cut` si tara alto (0,49): la carica stimata
cresce già dal ritardo appreso, prima del calore vero. Con `Tr_reg` appreso vale la regola del 90 %
della salita, che non ha il difetto dei tubi tiepidi. Un `h_cut` tarato male si azzera importando
`M hc=0.330` e `W hc=0` (§12.1).

---

## 24. Regime dell'acqua e previsioni più stabili (0.2.5)

Quattro difetti emersi con le sonde di mandata e ritorno e con setpoint manuali.

### 24.1 Quali letture contano per il regime

`Tf_reg` e `Tr_reg` si imparano nei momenti stabili. Durante la priorità all'acqua sanitaria anche
l'acqua del circuito può sembrare stabile, ma è tiepida e va scartata. Fino alla 0.2.4 si guardava
solo **quanto è calda la mandata**: oltre 5 °C sotto il valore noto era acqua sanitaria. Se la
caldaia veniva abbassata, o `t_flow_c` era troppo alto, ogni lettura vera finiva scartata e il
valore non si muoveva **mai più**.

Ora si guarda se **il circuito riceve calore**:

| Situazione (regime noto 70 / 62) | Mandata / ritorno | 0.2.4 | 0.2.5 |
| :--- | :--- | :--- | :--- |
| caldaia normale | 70 / 62 | usata | usata |
| caldaia abbassata | 64 / 58 | **scartata** | usata: 6 °C di differenza |
| acqua sanitaria | 45 / 43 | scartata | scartata: 2 °C di differenza |

- Differenza minima: 3 °C, e almeno metà di quella a regime se è nota. Un impianto che lavora
  sempre con meno di 3 °C non impara il regime.
- Mandata entro 5 °C da quella nota: media lenta, come prima.
- Oltre, in su o in giù: **nuovo regime** dopo 15 minuti di mandata stabile in tutto, anche su più
  accensioni. Basta la mandata: con termosifoni lenti il ritorno non si stabilizza quasi mai. Il
  ritorno nuovo si ricava in proporzione, `20 + (Tr − 20)·r` con `r = (Tf_nuova − 20)/(Tf − 20)`, e
  poi si affina con le misure.
- **`t_flow_c` è una stima**: la prima mandata misurata la sostituisce dopo 3 minuti stabili, sia più
  alta sia più bassa. Conviene mettere il valore più vicino al vero. Con un modello già salvato
  conta il suo `Tf`, non `t_flow_c`.

Questa regola **non** decide quando finisce un'interruzione per l'acqua sanitaria. Quella è la regola
di `heat_blocked` (§3): il blocco finisce quando la mandata torna entro 5 °C da `Tf_reg`. Non è
cambiata, ma con un regime giusto funziona: con `Tf_reg` bloccato troppo in alto aspettava sempre i
30 minuti massimi.

### 24.2 `P` riscalata

`P` è quanto i termosifoni scaldano la stanza, in °C/h, con l'acqua a regime. Se la caldaia viene
regolata diversamente gli stessi termosifoni rendono diversamente (EN 442, come in `φ`):

```text
P_nuova = P · r^1,3        r = (Tf_nuova − 20) / (Tf_vecchia − 20), fattore fra 0,6 e 1,5
```

Esempio, mandata da 70 a 64 °C: `r` = 0,88, `P` da 1,10 a 0,93 °C/h.

- Si fa una volta per ogni nuovo regime, in entrambe le direzioni; poi `P` continua a essere
  appresa come sempre.
- **Non** si fa quando la prima misura sostituisce `t_flow_c`: `P` era già stata imparata con l'acqua
  vera, era sbagliata solo la stima.
- Senza, `P` si corregge da sola solo in settimane, perché il suo peso è ormai alto, e nel frattempo
  la pre-accensione parte tardi.

Test nativi, casa di riferimento con le sonde, 4 semi, arrivo medio dal giorno 14 rispetto a
`S − margine`:

| Caso | 0.2.4 | 0.2.5 |
| :--- | :--- | :--- |
| caldaia da 70 a 60 °C il giorno 12 | −0,67 °C, peggiore 1,18 | **−0,04 °C**, peggiore 0,42 |
| caldaia da 60 a 70 °C il giorno 12 | `Tf_reg` ferma a 60 | 70, arrivo −0,08 °C |
| `t_flow_c` 70, caldaia a 60 | `Tf_reg` ferma a 70 | 60, arrivo −0,04 °C |

### 24.3 Spegnimento di fine fascia al massimo `L + 3·τ_rad` prima

Il veto di fine fascia (§6.2, punto 7) guardava fino a 4 ore avanti. Il calore dei termosifoni aiuta
per circa `3·τ_rad`: fermarsi prima non recupera nulla, lascia solo la stanza più fredda, e una
previsione così lunga segue il rumore della sonda. Insieme alla media di `q` (§4.5):

| Casa simulata con acqua sanitaria e un manuale ogni tanto | Brevi al giorno, 0.2.4 → 0.2.5 | Scarto medio dal setpoint |
| :--- | :--- | :--- |
| due inerzie, fine pre-accensione anticipata | 1,04 → 0,16 | −0,18 → −0,13 °C |
| due inerzie, continua | 0,89 → 0,09 | −0,17 → −0,11 °C |
| una inerzia, anticipata | 1,06 → 0,36 | −0,12 → −0,08 °C |
| una inerzia, continua | 0,56 → 0,05 | −0,08 → −0,06 °C |

"Brevi": accensioni fino a 6 minuti o pause sotto i 10; 4 sequenze di 35 giorni utili. Consumo: +0–1 %.
**Prezzo**: nella casa a due inerzie gli arrivi oltre 0,7 °C sotto il setpoint passano da circa 15 a
18–23 %, con l'arrivo medio invariato (−0,01 °C). Dipende dalle due inerzie (§24.5).

Con la fine anticipata della pre-accensione la media di `q` serve; con quella continua basterebbe
il limite. La scelta fra i due modi è anche di comfort: in quella casa, con l'anticipata, i
termosifoni sono più freddi all'inizio della fascia (43 contro 47 °C) ma più caldi dopo un'ora (51
contro 49 °C).

### 24.4 Valutato e lasciato fuori

- **Carica dall'acqua senza `Tr_reg`.** La carica dei termosifoni si stima in due modi: con il
  **calcolo** (accesa da 20 minuti, quindi quasi carichi), che durante l'acqua sanitaria sbaglia, e
  con la **misura** (acqua a 28 °C, quindi freddi), che lo corregge (§18.4). Per tradurre i gradi in
  carica serve il regime, quindi finché `Tr_reg` è ignoto la misura è spenta e un'acqua sanitaria
  lunga può far credere deboli i termosifoni e abbassare `P`. Usare un ritorno ipotizzato aiuta, ma
  in una prova su sei ha spinto `P` oltre 1,4 con un valore vero vicino a 0,8.
- **Primo passo più piccolo.** Con peso sotto 2 una sola misura può spostare un parametro fino al
  50 %. Ridurlo al 25 % non ha dato un beneficio chiaro e rallenterebbe chi parte da valori iniziali
  lontani dal vero. Se un valore è scritto a mano basta dichiararne la fiducia: `W P=5` invece di
  `W P=0`. Nelle prove l'acqua sanitaria lunga portava `P` da 1,10 fino a 0,81 con peso 0, e non
  sotto 1,04 con peso 5.
- **Escludere l'acqua sanitaria dall'apprendimento**: peggiora gli arrivi, come già visto in §3.

### 24.5 Due inerzie

Mentre si scalda, una stanza può rispondere in due tempi: prima l'aria, poi i muri. Con una sola `P`
le accensioni brevi insegnano un valore alto e quelle lunghe uno basso, quindi un preriscaldamento
lungo dopo giorni di accensioni brevi parte tardi. Un prototipo con uno stato in più non ha
migliorato gli arrivi e ha peggiorato la casa a una sola inerzia: resta fuori, in attesa di dati
(§16, punto 10).

