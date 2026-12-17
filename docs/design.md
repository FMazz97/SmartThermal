# SmartThermal — Documento di progetto

> Stato: **implementato in v0.1.0**. Le scelte cambiate o precisate durante
> l'implementazione sono riportate nelle sezioni relative e riassunte in §17.
> Ogni decisione qui riportata è stata concordata; le voci marcate **[APERTO]** sono
> ancora da confermare (sezione 16).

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
│       ├── smart_thermal_text.cpp     ← formato testuale (escludibile)
│       ├── smart_thermal_room.h/.cpp  ← ciclo di update, linea temporale, decisione, API
│       ├── smart_thermal_model.cpp    ← osservatore e simulazione
│       └── smart_thermal_learn.cpp    ← apprendimento, finestra, anomalie
├── examples/
│   ├── SimulatedRoom/        (Arduino, stanza simulata: gira senza hardware)
│   ├── ScheduleText/         (Arduino, editor testuale del programma da seriale)
│   ├── simulated_room/       (ESP-IDF)
│   └── schedule_text/        (ESP-IDF)
├── test/native/              ← test su PC (simulazione di giorni interi) — escluso dai pacchetti
└── scripts/, .githooks/, .github/, .gitattributes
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
    float   t_flow;          // mandata misurata °C, NAN = usa config t_flow_c
    float   heat_power_w;    // potenza idraulica misurata W (mandata, ritorno, portata), NAN = n.d.
} SMART_THERMAL_Inputs;
// smart_thermal_make_inputs(time, t_room, t_ext) imposta i campi opzionali a "non disponibile".

uint8_t smart_thermal_room::update(const SMART_THERMAL_Inputs& in);   // 1 = ON, 0 = OFF
```

- La chiamata è prevista **ogni 60 s**, ma è tollerante a intervalli irregolari.
- `heat_actual` predispone il multi-zona (§13). Con `-1` la stanza assume che il
  riscaldamento segua la propria uscita. Quando un altro termostato (es. il bagno) accende
  i termosifoni e lo si sa, il modello usa il dato reale per l'apprendimento.
- **Porta aperta per la potenza termica misurata** (sonde su mandata, ritorno e portata):
  in v0.1 `heat_power_w` serve a ricavare lo stato reale del riscaldamento quando
  `heat_actual` è sconosciuto (`potenza > heat_power_on_w`, default 100 W) ed è esposto
  in diagnostica. `t_flow` misurata sostituisce `t_flow_c` nella correzione EN 442.
  Evoluzione prevista: usare la potenza misurata al posto della carica virtuale `h`, così
  `L` e `τ_rad` diventano misure dirette invece che stime.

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
φ(T)     = ((T_flow − T) / (T_flow − 20))^1.3     (EN 442; φ ≡ 1 se T_flow = 0 → disabilitato)
```

| Parametro | Unità | Default (casa poco isolata) | Limiti di plausibilità |
| :--- | :--- | :--- | :--- |
| `k` (dispersione; `1/k` = costante di tempo della casa) | 1/h | 1/25 | `1/k` ∈ [3, 200] h |
| `P` (potenza dei termosifoni sulla stanza) | °C/h | 2,0 | [0,3 ; 10] |
| `τ_rad` (inerzia dei termosifoni) | min | 25 | [3 ; 120] |
| `L` (ritardo caldaia: accensione, priorità acqua sanitaria) | min | 5 (media) + dispersione | [0 ; 30] |
| `T_flow` (mandata nominale, **opzionale**) | °C | 0 = disabilitato | 0 oppure [35 ; 85] |

`T_flow` è facoltativo perché non tutti possono leggere la mandata della caldaia. Se vale 0,
`φ ≡ 1` e `P` resta costante: il modello funziona comunque, solo con una cessione un po'
meno precisa al variare della temperatura della stanza. Nell'impianto di riferimento la
mandata è impostata a 60 °C: il valore lo passa il programma principale (`t_flow_c`,
oppure misurato in `t_flow`).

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

Costo stimato: circa 100 operazioni float a ogni `update`.

### 4.4 Profilo orario degli apporti interni

`q` viene anche appreso come **profilo orario dei giorni feriali**: 24 celle `int8_t`,
aggiornate con media mobile esponenziale solo con dati affidabili. Esempio: alle 19–21
si cucina, quindi `q > 0`; alle 5–7 `q ≈ 0`, scaldano solo i termosifoni.

Feriali e festivi sono trattati in modo diverso:

| Tipo di giorno | Apprendimento del profilo | Peso del profilo nelle predizioni |
| :--- | :--- | :--- |
| **Feriale** (maschera configurabile, default lun–ven) | sì | 0,5 (prudente) |
| **Festivo** (gli altri giorni) | no: giornate poco ripetibili (fuori casa o in casa) | 0: solo il `q̂` attuale, che decade verso 0 |
| Qualunque giorno con vacanza o "giornata fuori" attiva | no (casa vuota, falserebbe il profilo) | 0 |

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

Su ESP32 il costo è trascurabile; sul Mega qualche decina di ms al minuto.

---

## 5. Apprendimento pesato per affidabilità

### 5.1 Cosa si stima e quando

| Parametro | Condizione di stima | Metodo |
| :--- | :--- | :--- |
| `k` | OFF, `h < 0,05`, `q` (profilo + osservatore) piccolo, `T_ext` valida, finestra ≥ 45 min | regressione della pendenza su `(T − T_ext)` |
| `P` | ON, `h > 0,6`, finestra ≥ 20 min | `P = (pendenza + k·(T−T_ext) − q_prior) / mean(h·φ)` |
| `τ_rad` | dopo ogni OFF con `h ≥ 0,5`, in ore "tranquille" del profilo (\|q_prior\| ≤ 0,3) | **forma** del calore rilasciato: due finestre consecutive di durata `W = clamp(τ, 10, 45)` min, `τ = W / ln(I1/I2)`; indipendente da `P` e dalla carica stimata. Peso ridotto se `q̂` cambia durante l'evento (cucina che inizia) |
| `L` | a ogni ON con `h < 0,5` | percorso "ombra" senza riscaldamento: primo superamento di 0,12 °C, meno il tempo che un ritardo del primo ordine impiega ad accumularlo |
| profilo `q` | giorni feriali, affidabilità ≥ soglia, termosifoni quasi freddi (`h < 0,3`), niente vacanza/assenza | media oraria, poi media mobile esponenziale (0,2 per giorno) |

Senza `T_ext` (§10) `k` resta congelato e la `T_ext` virtuale assorbe le perdite;
`P` continua a essere stimato rispetto alla `T_ext` virtuale (se aggiornata da meno di
6 h), insieme a `τ_rad`, `L` e al profilo `q`.

Nota d'implementazione: una prima versione stimava `τ_rad` dall'eccesso di calore
diviso per `P·h0`. Nei test entrava in un circolo vizioso (τ alto → carica stimata bassa
→ τ ancora più alto) e veniva contaminata dalla cucina serale; il metodo a due finestre
lo ha risolto.

### 5.2 Peso di affidabilità `w ∈ [0,1]`

Per ogni finestra o evento si calcola

```text
w = w_fit · w_model · w_span · w_state
```

| Fattore | Formula indicativa | Finestra aperta | Raffreddamento notturno |
| :--- | :--- | :--- | :--- |
| `w_fit`: regolarità | `exp(−(rms_residui / 0,05 °C)²)` sul fit della finestra | curva spezzata → ≈ 0 | curva dolce → ≈ 1 |
| `w_model`: coerenza | `exp(−(\|osservato − previsto\| / 0,3 °C/h)²)` | crollo → 0 | ≈ 1 |
| `w_span`: informatività | `min(1, durata/60 min) · min(1, ΔT/0,5 °C)` | breve → basso | lunga → 1 |
| `w_state`: condizioni | 1 se le condizioni di §5.1 valgono, altrimenti 0 | | |

### 5.3 Aggiornamento, guadagno, oblio

Per ogni parametro θ si accumula l'informazione `W`:

```text
W ← min(λ·W + w, W_max)
θ ← θ + (w / W) · (θ_stima − θ)        poi saturato ai limiti di plausibilità
```

- All'inizio `W` è piccolo: il guadagno è alto e l'apprendimento rapido.
- A regime il guadagno minimo è `1/W_max`: è l'**oblio stagionale**, tarato su un tempo di
  dimezzamento di circa 2 settimane di dati buoni (es. per `k`, circa 14 notti).
- Un singolo dato anche molto affidabile non sposta un parametro maturo più di quanto
  pesa: ogni passo è limitato a ±20 % del valore corrente.

`L` si stima come media e dispersione (media mobile esponenziale della deviazione
assoluta). La pre-accensione usa `L_media + 0,5·dispersione`, così i ritardi dovuti
all'acqua sanitaria sono coperti.

### 5.4 Anomalie

Un evento è anomalo quando `|osservato − previsto|` resta oltre soglia per ≥ 3 campioni.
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

Si espone un solo valore, 0–100 %, che combina i `W/W_max` di `k`, `P`, `τ_rad` e `L`.
Sotto la soglia `SMART_THERMAL_CONF_MIN` (default 30 %) si resta in modalità BASIC (§10).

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
Per calcolare giorno e minuto di un istante futuro si somma un delta all'ora locale
corrente; un cambio d'ora legale dentro l'orizzonte viene ignorato, con errore massimo
di 1 h solo in quelle due notti.

### 6.2 Ordine di valutazione a ogni `update`

0. **Accensione forzata attiva** (§8, `force_on_for`) → ON, indipendentemente dalla
   temperatura, dalla finestra aperta e dal guasto del sensore. Unico limite: la
   soglia di sicurezza `force_max_c`, se impostata.
1. **Guasto del sensore interno** → comportamento configurabile (§10): default OFF.
2. **Antigelo**: `T < 5,0 °C` → ON, finché `T ≥ 5,5 °C`. Vale sopra tutto il resto.
3. **Finestra aperta attiva** (§9.5) → OFF.
4. **Pre-accensione**: per ogni cambio verso l'alto di `S(t)` entro l'orizzonte (tetto
   configurabile, 0 = solo limite di sicurezza a 24 h), si chiede ON se
   `now + predict_time_to_reach(S_next − margine_arrivo) ≥ t_cambio`.
   La condizione è monotona: ogni minuto di attesa la stanza è più fredda.
5. **Regolazione** su `S_now`, predittiva, con **soglie a ±0,1 °C** (es. `S = 20,0`:
   accende a 19,9, spegne a 20,1):
   - **ON** se `T` prevista a `now + L` (restando spenti) è `≤ S_now − 0,1`;
   - **OFF** se `predict_peak(u=0) ≥ S_now + 0,1` (spegnimento anticipato).

   La banda di 0,2 °C vale circa 3 passi di quantizzazione del DS18B20 (0,0625 °C). In
   più la `T` usata è quella filtrata dall'osservatore, non la lettura grezza: questo
   basta contro i pendolamenti, senza tempi minimi.
6. **Veti sulla regolazione** (non sulla pre-accensione):
   - **spegnimento anticipato a fine fascia**: se c'è un cambio verso il basso entro
     l'orizzonte di coasting e `predict_T_at(t_cambio, u=0) ≥ S_now − margine_fine`, OFF;
   - **niente accensioni brevi prima di un cambio verso il basso**: se il prossimo cambio
     verso il basso arriva entro `guardia_breve` (default auto = `L + τ_rad`), e
     `T ≥ S_now − tolleranza_breve` e `T ≥ S_next`, ON viene negato.
7. **Tempi minimi ON/OFF**: disponibili in configurazione ma **disattivati** (0) di
   default. Le soglie a ±0,1 °C sono sufficienti.

### 6.3 Margine di arrivo

All'ora di inizio fascia l'obiettivo è `S − 0,5 °C` (configurabile). Da quel momento
interviene la regolazione del punto 5:

- nelle giornate fredde il picco previsto resta sotto `S` più a lungo, quindi i
  termosifoni restano accesi ancora per un po' (circa mezz'ora);
- nelle giornate miti l'inerzia basta, il picco previsto supera presto la soglia e il
  sistema spegne quasi subito, evitando il surriscaldamento.

### 6.4 Stati esposti

`SMART_THERMAL_STATE_IDLE`, `_PREHEAT`, `_HEATING`, `_COASTING` (OFF sfruttando il calore
residuo: spegnimento anticipato o fine fascia), `_WINDOW`, `_ANTIFREEZE`, `_FORCED`,
`_FAULT`.

---

## 7. Programmazione settimanale

### 7.1 Modello dati

- **Livelli**: fino a 8, ognuno con nome (max 11 caratteri + `\0`, copiato dentro
  l'oggetto, senza spazi per il formato testuale §7.3) e temperatura. Esiste un livello speciale riservato
  `OFF` (indice `SMART_THERMAL_LEVEL_OFF`), che equivale al solo antigelo.
- **Punti di cambio**: fino a **10 per giorno**, ognuno con `{minute_of_day, level}`.
  Granularità al minuto. Ogni punto vale fino al punto successivo, **anche oltre la
  mezzanotte e il cambio di settimana** (domenica → lunedì).
- Una settimana interamente vuota equivale a OFF (solo antigelo).
- Antigelo globale fisso a 5,0 °C (configurabile), sempre attivo.

```cpp
typedef struct { char name[12]; int16_t temp_dc; } SMART_THERMAL_Level;      // decimi di °C
typedef struct { uint16_t minute; uint8_t level; } SMART_THERMAL_Switch;
typedef struct { uint8_t count; SMART_THERMAL_Switch pts[10]; } SMART_THERMAL_Day;
typedef struct {
    uint16_t            magic, version;
    uint8_t             level_count;
    SMART_THERMAL_Level levels[8];
    SMART_THERMAL_Day   days[7];
    uint16_t            crc;
} SMART_THERMAL_Program;     // ≈ 340 byte su AVR
```

### 7.2 API (core snake_case; la facade deriva i nomi camelCase)

```cpp
// livelli
int8_t  add_level(const char* name, float temp_c);               // indice o -1
bool    set_level(uint8_t idx, const char* name, float temp_c);
bool    get_level(uint8_t idx, char* name_out, float* temp_out) const;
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
D Mon-Fri 06:00=Comfort 08:30=Eco 17:30=Comfort 22:30=Notte
D Sat,Sun 08:00=Comfort 23:30=Notte
D Wed 06:00=Comfort 22:30=Notte  ← una riga successiva sovrascrive solo quel giorno
```

```cpp
SMART_THERMAL_Err parse_line(const char* line, uint8_t* err_pos);  // applica subito se valida
void              print_program(void (*write)(const char* line)) const;
```

- Ogni riga è atomica: se è sbagliata non modifica nulla, e `err_pos` indica il
  carattere che ha causato l'errore (per rispondere "errore alla colonna 14").
- Livelli richiamati per nome o per indice.
- Costo stimato su AVR: circa 1,5 KB di flash, nessuna RAM aggiuntiva se non lo stack
  della riga. Escludibile con `#define SMART_THERMAL_NO_TEXT`.

Confine di responsabilità con il codice esterno (es. bot Telegram):

| Nella libreria | Nel codice esterno |
| :--- | :--- |
| Formato testuale del **programma** (è legato al modello dati e alla sua validazione) | Trasporto: Telegram, seriale tra Mega ed ESP01, MQTT… |
| API strutturate per override, vacanza, giornata fuori, diagnostica | Comandi utente (`/fuori 18:30`, `/stato`, `/boost 22 30`), autenticazione, testi dei messaggi, lingua |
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
  - durante l'assenza il profilo degli apporti interni non viene appreso (§4.4).

---

## 9. Funzioni di comfort e risparmio

### 9.1 Pre-accensione

Vedi §6.2 punto 4. Il tetto massimo è configurabile e disattivabile (0 = solo il limite
di sicurezza a 24 h).

### 9.2 Spegnimento anticipato (anti-overshoot)

Vedi §6.2 punto 5.

### 9.3 Spegnimento anticipato a fine fascia

Vedi §6.2 punto 6, primo veto. Margine di fine fascia configurabile (default 0,5 °C).

### 9.4 Nessuna accensione breve prima di un cambio verso il basso

Vedi §6.2 punto 6, secondo veto.

### 9.5 Finestra aperta

Approccio tipico delle valvole termostatiche smart: rilevamento dal calo rapido, stop
del riscaldamento per un tempo limitato, poi ripresa. La chiusura non si rileva
direttamente, quindi la si stima.

- **Rilevamento**: per ≥ 3 campioni consecutivi la pendenza osservata è più negativa di
  quella prevista di almeno 3 °C/h (≈ −0,15 °C in 3 min oltre il modello). Inoltre il calo
  assoluto deve essere ≥ 0,25 °C.
- **Azione**: OFF, stato `WINDOW`. L'antigelo resta comunque prioritario.
- **Fine** alla prima di queste condizioni:
  - **recupero**: per 5 minuti consecutivi la pendenza torna ≥ quella prevista meno
    0,5 °C/h. La stanza smette di crollare, cioè la finestra è stata chiusa. Serve
    comunque un minimo di 5 minuti di stop;
  - **timeout**: default 30 minuti, configurabile. Dopo il timeout si riprende anche se
    la finestra è ancora aperta.
- **Dopo la fine**: nuovo rilevamento possibile solo dopo 10 minuti. Apprendimento
  bloccato per 60–120 minuti in base alla gravità (§5.4).
- Disattivabile da configurazione.

---

## 10. Modalità degradate

| Modalità | Condizione | Comportamento |
| :--- | :--- | :--- |
| `FULL` | `t_room` e `t_ext` valide, affidabilità ≥ soglia | modello completo, apprendimento completo |
| `INDOOR_ONLY` | `t_ext` = NAN o non aggiornata da > 30 min (configurabile) | **T_ext virtuale** = `T + (pendenza_OFF − q_prior)/k`, aggiornata solo nei tratti affidabili OFF con `h ≈ 0`, mantenuta altrimenti. Pre-accensione e anti-overshoot attivi. `k` congelato; si apprendono `P` (rispetto alla `T_ext` virtuale), `τ_rad`, `L` e il profilo `q`. Va bene anche come modalità permanente senza sonda esterna. |
| `BASIC` | affidabilità < soglia (primo avvio) | termostato con soglie ±0,1 °C + pre-accensione a tempo fisso (default 60 min) + spegnimento anticipato con i parametri di default. Raccoglie dati per l'apprendimento. |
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
- `is_window_open()`, `is_anomaly()`.

Gli accumulatori `W`, gli stati del filtro e le finestre di stima **non** vengono esposti.

---

## 12. Persistenza

Due blob indipendenti, ognuno con `magic`, `version` e `crc16`:

```cpp
void              export_params(SMART_THERMAL_Params* out) const;      // modello appreso
SMART_THERMAL_Err import_params(const SMART_THERMAL_Params* in);
void              get_program(SMART_THERMAL_Program* out) const;       // §7.2
SMART_THERMAL_Err set_program(const SMART_THERMAL_Program* in);
```

`SMART_THERMAL_Params` contiene `k, P, τ_rad, L` (media e dispersione), i `W`, il profilo
`q[24]` e `T_ext` virtuale: circa 70 byte. Il chiamante decide dove e quando salvarlo
(es. ogni 6 h, o alla variazione di affidabilità). Il layout binario dipende dalla
piattaforma (allineamento): i blob non sono portabili tra AVR ed ESP32.

---

## 13. Multi-zona (predisposizione, non implementato in v0.1)

Caso reale: soggiorno-cucina (centralina e apprendimento) e bagno (secondo termostato)
condividono la caldaia e il circuito.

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
| `t_flow_c` | 0 (off) | correzione EN 442, opzionale |
| `gain_profile_weight` | 0,5 | peso del profilo `q` nelle predizioni (feriali) |
| `learning_enable` | sì | |
| `conf_min` | 30 % | affidabilità per uscire da `BASIC` |
| `heat_power_on_w` | 100 W | potenza misurata sopra cui il riscaldamento è "acceso" |
| parametri iniziali `k, P, τ_rad, L` | §4.1 | sovrascrivibili prima dell'apprendimento |

---

## 15. Esempi e test

- **Esempi** (Arduino ed ESP-IDF): stanza simulata con il modello di §4 e parametri
  "veri" diversi da quelli di default. La libreria li impara dal vivo e la seriale mostra
  stati, previsioni e affidabilità. In più un esempio di caricamento e stampa del
  programma.
- **Test nativo** (`test/native/`, PC, `SMART_THERMAL_NATIVE`): simulazione di giorni
  interi con `T_ext` variabile, finestre aperte, cucina e ritardi dell'acqua sanitaria.
  Metriche: errore all'ora di arrivo, overshoot, tempo di convergenza dei parametri.
- Verifiche della skill: `check_versions.py`, `arduino-lint`, `pio pkg pack`,
  `compote --dry-run`, build `idf.py` fuori albero, banchi PlatformIO esterni.

Risultati v0.1.0 (test nativo, casa "vera" con 1/k = 18 h, P = 3,2 °C/h, τ = 35 min,
ritardo 3 min o 9 min con acqua sanitaria, cucina nei feriali, DS18B20 quantizzato):

| Scenario | Errore all'arrivo (medio / max) | Overshoot max | Parametri appresi |
| :--- | :--- | :--- | :--- |
| Sonda esterna, 28 giorni, finestra aperta il giorno 9 | 0,11 / 0,35 °C | 0,24 °C | 1/k 18,5 h, P 3,19, τ 33, L 4,6 |
| Inverno freddo (Te da −6 a +2 °C) | 0,10 / 0,18 °C | 0,18 °C | 1/k 18,7 h, P 3,15, τ 33 |
| Solo temperatura interna | 0,17 / 0,44 °C | 0,22 °C | P 3,10, τ 32 |

Build: Mega 2560, ESP8266 e ESP32 (Arduino), ESP32 ESP-IDF 5.1.1, MSVC `/W4`, avr-g++
`-Wall -Wextra -Wconversion -Wsign-conversion` senza avvisi.

---

## 16. Punti aperti

1. `compote component upload --dry-run` e `arduino-lint` non sono stati eseguiti (non
   installati nell'ambiente di sviluppo): da fare prima del primo rilascio.
2. Prova su hardware reale: tempo di esecuzione di `update()` sul Mega (stima: decine di
   ms al minuto, fino a qualche centinaio con orizzonte di 24 h e `t_flow_c` impostato).
3. Helper multi-zona `smart_thermal_group` (§13) e uso diretto della potenza misurata.
4. **[DA SISTEMARE] Apprendimento con casa vuota.** Oggi vacanza e "giornata fuori"
   escludono il profilo `q` dall'apprendimento (§4.4, §8). Sono invece i momenti migliori
   per istruire il modello:
   - **di notte** il raffreddamento dipende solo dal salto termico tra stanza ed esterno,
     senza cucina né attività umane: dati ideali per `k` (e per la `T_ext` virtuale);
   - **di giorno** l'unico disturbo possibile è il sole dalle finestre (se c'è e le
     tapparelle sono alzate).

   Da progettare: con casa vuota trattare `q` come noto (≈ 0 di notte, solo sole di
   giorno), dare più peso alle stime di `k`, `P`, `τ_rad`, `L`, e capire come separare
   o imparare il contributo solare.
5. **[DA SISTEMARE] Portabilità dei dati tra ESP32 e AVR.** I blob di
   `SMART_THERMAL_Params` e `SMART_THERMAL_Program` dipendono dall'allineamento della
   piattaforma (§12) e non si possono spostare tra MCU. Non servono dati segreti: il
   punto è avere un formato leggibile e portabile, invece di copiare la struttura grezza.
   Da progettare: export/import delle due strutture in un formato indipendente dalla
   piattaforma (testuale come §7.3, oppure binario serializzato campo per campo).

## 17. Variazioni rispetto al progetto approvato

| Punto | Progetto | Implementazione |
| :--- | :--- | :--- |
| Ingressi | `t_room`, `t_ext`, `heat_actual` | in più `t_flow` e `heat_power_w` (porta aperta, §3) |
| `INDOOR_ONLY` | `k` e `P` congelati | solo `k` congelato, `P` appreso rispetto alla `T_ext` virtuale |
| Stima di `τ_rad` | eccesso di calore / `P·h0` | forma a due finestre, ore tranquille, peso sul cambio di `q̂` (§5.1) |
| Profilo `q` | dati affidabili | anche termosifoni quasi freddi (`h < 0,3`) |
| Segmenti di `P` | `h > 0,9` | `h > 0,6` con normalizzazione su `mean(h·φ)`: a regime le accensioni sono brevi |
| File | `smart_thermal_room`, `smart_thermal_schedule` | core diviso in 6 `.cpp` (§1.1), stesse classi |
