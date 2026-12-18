# SmartThermal — Documento di progetto

> Stato: **implementato in v0.1.0** (non ancora pubblicata), comprese le aggiunte del
> secondo giro di progettazione: apprendimento con casa vuota (§4.4, §5.6), export
> portabile testuale e binario (§12), impulso "scalda termosifoni" (§9.6).
> Le scelte cambiate o precisate durante l'implementazione sono riportate nelle sezioni
> relative e riassunte in §17. I punti ancora aperti sono in §16.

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
└── scripts/                  ← check_versions.py, serial_csv_logger.py (logger CSV da seriale)
    .githooks/, .github/, .gitattributes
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
    float   t_return;        // ritorno misurato °C, NAN = n.d.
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
  `t_flow` e `t_return` insieme fermano l'impulso "scalda termosifoni" e tarano la carica
  che significa "termosifoni caldi" (§9.6).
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
| Qualunque giorno con vacanza o "giornata fuori" attiva | no (casa vuota, falserebbe il profilo); in compenso i dati notturni pesano di più per il modello (§5.6) | 0 |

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
| `h_cut` (carica "termosifoni caldi") | a ogni ON con `h < 0,2`, solo se ci sono le sonde di mandata e ritorno | carica stimata nell'istante in cui `mandata − ritorno` scende sotto `pulse_dt_c` dopo esserci stata sopra (§9.6) |

`q_prior` è il valore del profilo per l'ora corrente nei giorni feriali di casa abitata;
vale 0 nei festivi e **sempre 0 con la casa vuota** (vacanza o giornata fuori).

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
| `w_model`: coerenza | `exp(−(\|osservato − previsto\| / s)²)`, con `s = 0,3 + 3·(1 − affidabilità del parametro)` °C/h: largo finché il parametro è poco noto, stretto quando è maturo | crollo → 0 | ≈ 1 |
| `w_span`: informatività | `min(1, durata/60 min) · (0,3 + 0,7·min(1, ΔT/0,3 °C))` | breve → basso | lunga → 1 |
| `w_state`: condizioni | 1 se le condizioni di §5.1 valgono, altrimenti 0 | | |
| casa vuota di notte | × 1,5 (§5.6) | | |

Gli eventi (`τ_rad`, `L`) hanno pesi propri: affidabilità dei parametri da cui dipendono,
quantità di calore osservata, stabilità di `q̂` durante l'evento.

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
`1,5·(1 + 2·(1 − affidabilità))` °C/h: larga finché il modello è poco noto. L'evento
finisce dopo 5 minuti con lo scarto sotto metà soglia.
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
1. **Impulso "scalda termosifoni" attivo** (§9.6) → ON, anche con finestra aperta o
   sensore guasto, senza limite di temperatura della stanza.
2. **Guasto del sensore interno** → comportamento configurabile (§10): default OFF.
3. **Antigelo**: `T < 5,0 °C` → ON, finché `T ≥ 5,5 °C`. Vale sopra tutto ciò che segue.
4. **Finestra aperta attiva** (§9.5) → OFF.
5. **Pre-accensione**: per ogni cambio verso l'alto di `S(t)` entro l'orizzonte (tetto
   configurabile, 0 = solo limite di sicurezza a 24 h), si chiede ON se
   `now + predict_time_to_reach(S_next − margine_arrivo) ≥ t_cambio`.
   La condizione è monotona: ogni minuto di attesa la stanza è più fredda.
6. **Regolazione** su `S_now`, predittiva, con **soglie a ±0,1 °C** (es. `S = 20,0`:
   accende a 19,9, spegne a 20,1):
   - **ON** se `T` prevista a `now + L` (restando spenti) è `≤ S_now − 0,1`;
   - **OFF** se `predict_peak(u=0) ≥ S_now + 0,1` (spegnimento anticipato).

   La banda di 0,2 °C vale circa 3 passi di quantizzazione del DS18B20 (0,0625 °C). In
   più la `T` usata è quella filtrata dall'osservatore, non la lettura grezza: questo
   basta contro i pendolamenti, senza tempi minimi.
7. **Veti sulla regolazione** (non sulla pre-accensione):
   - **spegnimento anticipato a fine fascia**: se c'è un cambio verso il basso entro
     4 h e `predict_T_at(t_cambio, u=0) ≥ S_now − margine_fine`, OFF;
   - **niente accensioni brevi prima di un cambio verso il basso**: se il prossimo cambio
     verso il basso arriva entro `guardia_breve` (default auto = `L + τ_rad`), e
     `T ≥ S_now − tolleranza_breve` e `T ≥ S_next`, ON viene negato.
8. **Tempi minimi ON/OFF**: disponibili in configurazione ma **disattivati** (0) di
   default. Le soglie a ±0,1 °C sono sufficienti. Non valgono per accensione forzata,
   impulso, antigelo e finestra aperta.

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

`SMART_THERMAL_Program` è la vista in memoria, comoda per costruire un programma da
codice. Per salvare o trasferire il programma si usano gli export portabili di §12.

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
- Tutti gli override sono **solo API**: i comandi testuali o remoti li costruisce il codice
  esterno.

---

## 9. Funzioni di comfort e risparmio

### 9.1 Pre-accensione

Vedi §6.2 punto 5. Il tetto massimo è configurabile e disattivabile (0 = solo il limite
di sicurezza a 24 h).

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

- **Con le sonde di mandata e ritorno** (`t_flow`, `t_return`): stop quando
  `mandata − ritorno < pulse_dt_c` (default 15 °C), ma solo dopo che la differenza è
  stata sopra la soglia almeno una volta: prima che la caldaia parta mandata e ritorno
  sono entrambi freddi.
- **Senza sonde**: stop quando la carica stimata `h` raggiunge `h_cut`. Il default
  `init_pulse_hcut = 0,33` dà circa 15 minuti con i parametri iniziali (`L` = 5 min,
  `τ_rad` = 25 min). Con l'apprendimento di `L` e `τ_rad` la durata si corregge da sola.
- **Taratura**: a ogni accensione da termosifoni freddi (`h < 0,2`), se le sonde ci sono,
  la carica stimata nell'istante in cui `mandata − ritorno` scende sotto soglia aggiorna
  `h_cut`. Le sonde tarano così il modello: anche senza sonde, dopo, la durata resta quella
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
| `BASIC` | affidabilità < soglia (primo avvio) | termostato con soglie ±0,1 °C + pre-accensione a tempo fisso (default 60 min) + spegnimento anticipato con i parametri di default, con 0,2 °C di tolleranza in più sul picco previsto. Raccoglie dati per l'apprendimento. |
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
- `is_house_empty()` (vacanza o giornata fuori), `get_heat_power_w()`;
- `is_window_open()`, `is_anomaly()`.

Gli stati del filtro e le finestre di stima **non** vengono esposti. Gli accumulatori `W`
non hanno un getter: compaiono solo nell'export del modello (riga `W`), necessari per
replicare la stanza.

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
M Th=18.45 P=3.181 tau=33.85 L=4.35 Ld=2.63 Tev=nan hc=0.330   ← modello (print_model)
W k=75.5 P=37.1 tau=16.6 L=100.0 Tev=0.0 hc=0.0
Q 0.00 0.00 ... 1.00 0.70 0.00 -0.05 0.00
```

| Riga | Chiavi |
| :--- | :--- |
| `M` | `Th` costante di tempo della casa `1/k` (h), `P` (°C/h), `tau` = `τ_rad` (min), `L` e `Ld` media e dispersione del ritardo (min), `Tev` `T_ext` virtuale (°C, `nan` = ignota), `hc` = `h_cut` |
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

Perché serve comunque pensarci: la libreria non ricorda nulla tra un avvio e l'altro, ma
i dati salvati in EEPROM sopravvivono a un aggiornamento del firmware. Al primo avvio con
una libreria più nuova lo sketch rilegge byte scritti dalla versione precedente. Il testo
a chiavi lo gestisce senza perdite.

### 12.2 Binario portabile

```cpp
size_t            export_model_bin(uint8_t* buf, size_t size) const;     // 82 byte
SMART_THERMAL_Err import_model_bin(const uint8_t* buf, size_t len);
size_t            export_program_bin(uint8_t* buf, size_t size) const;   // ≤ 336 byte
SMART_THERMAL_Err import_program_bin(const uint8_t* buf, size_t len);
```

```text
'S' 'T' <formato=1> <tipo 'M'|'P'>  payload  <crc16 lo> <crc16 hi>
modello:   k, P, τ_rad, L, Ld, Tev, h_cut, W×6 (float32 LE), profilo q[24] (int8)
programma: n_livelli, livelli (nome[12], decimi °C int16 LE), 7 giorni (n, n×(minuto u16, livello u8))
```

- Scritto **campo per campo in little-endian**: gli stessi byte su AVR ed ESP32,
  indipendenti dall'allineamento delle strutture.
- Il buffer è del chiamante: la libreria non usa RAM propria
  (`SMART_THERMAL_MODEL_BIN_SIZE`, `SMART_THERMAL_PROGRAM_BIN_MAX`).
- Il byte di formato serve solo a riconoscere il layout: un formato sconosciuto è
  rifiutato con `ERR_VERSION`, così lo sketch può ripiegare sul testo o sui valori
  iniziali. CRC-16 contro EEPROM corrotta (`ERR_CRC`).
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
| `night_start_min` / `night_end_min` | 22:00 / 05:00 | fascia notturna della casa vuota (§5.6) |
| `pulse_dt_c` | 15 °C | fine impulso: `mandata − ritorno` sotto questa soglia |
| `pulse_timeout_min` | 30 | timeout di sicurezza dell'impulso (max 60) |
| `init_pulse_hcut` | 0,33 | carica iniziale "termosifoni caldi" (≈ 15 min con i parametri iniziali) |
| parametri iniziali `k, P, τ_rad, L` | §4.1 | sovrascrivibili prima dell'apprendimento |

---

## 15. Esempi e test

- **Esempi** (Arduino ed ESP-IDF): stanza simulata con il modello di §4 e parametri
  "veri" diversi da quelli di default. La libreria li impara dal vivo e la seriale mostra
  stati, previsioni e affidabilità. In più un esempio di caricamento e stampa di
  programma e modello, con copia binaria portabile in una seconda stanza.
- **Benchmark** (Arduino `Benchmark`, ESP-IDF `benchmark_idf`): lo stesso scenario del test
  nativo (`bench_sim.h`, due copie identiche, verificate dalla build PC) gira sulla scheda
  alla massima velocità per 28 giorni simulati più 2 con orizzonte di 24 h (caso peggiore).
  Una riga CSV per ora simulata: stanza, uscita, stato, tempo medio e massimo di
  `update()` in µs, memoria minima libera (AVR: RAM tra heap e stack con stack painting;
  ESP32: stack del task), parametri appresi, errore all'arrivo. Commenti `#`, colonne in
  `#cols:`, modello finale in `#M`/`#W`/`#Q`. La build PC scrive lo stesso CSV in
  `test/native/out/bench_pc.csv` come riferimento. Serve a chiudere il punto aperto 2 di
  §16 e a verificare che i calcoli float su AVR diano gli stessi risultati.
- **Logger** `scripts/serial_csv_logger.py`: righe `#` nel file `_info.txt`, intestazione
  da `#cols:`, registrazione automatica alla connessione.
- **Test nativo** (`test/native/`, PC, `SMART_THERMAL_NATIVE`): simulazione di giorni
  interi con `T_ext` variabile, finestre aperte, cucina, ritardi dell'acqua sanitaria e
  una settimana di vacanza. Metriche: errore all'ora di arrivo, overshoot, tempo di
  convergenza dei parametri. In più: export testuale e binario (round trip, tolleranza,
  CRC, formato), impulso con e senza sonde, timeout.
- Verifiche della skill: `check_versions.py`, `arduino-lint`, `pio pkg pack`,
  `compote --dry-run`, build `idf.py` fuori albero, banchi PlatformIO esterni.

Risultati v0.1.0 (test nativo, casa "vera" con 1/k = 18 h, P = 3,2 °C/h, τ = 35 min,
ritardo 3 min o 9 min con acqua sanitaria, cucina nei feriali, DS18B20 quantizzato):

| Scenario | Errore all'arrivo (medio / max) | Overshoot max | Parametri appresi |
| :--- | :--- | :--- | :--- |
| Sonda esterna, 28 giorni, finestra aperta il giorno 9 | 0,10 / 0,23 °C | 0,19 °C | 1/k 18,5 h, P 3,18, τ 34, L 4,4 |
| Inverno freddo (Te da −6 a +2 °C) | 0,12 / 0,26 °C | 0,17 °C | 1/k ≈ 18,7 h, P ≈ 3,15, τ ≈ 33 |
| Una settimana di vacanza a 16 °C (giorni 7–14) | 0,09 / 0,31 °C; rientro: +0,04 °C | 0,24 °C | 1/k 18,5 h, P 3,21, τ 34 |
| Solo temperatura interna | 0,23 / 0,43 °C | 0,21 °C | P ≈ 3,1, τ ≈ 32 |

Impulso "scalda termosifoni" (casa simulata con i parametri iniziali): 16 min senza
sonde; 9 min con sonde (e `h_cut` tarato da 0,33 a 0,17); 30 min di timeout se la
caldaia non parte.

Build: Mega 2560, ESP8266 e ESP32 (Arduino), ESP32 ESP-IDF 5.1.1, MSVC `/W4`, avr-g++
`-Wall -Wextra -Wconversion -Wsign-conversion` senza avvisi.

---

## 16. Punti aperti

1. `compote component upload --dry-run` e `arduino-lint` non sono stati eseguiti (non
   installati nell'ambiente di sviluppo): da fare prima del primo rilascio.
2. Benchmark su Mega (18/12/2026): risultati identici al riferimento PC, RAM libera minima
   5,9 KB, `update()` in media 31 ms, picchi di 0,5 s (1 s con orizzonte di 24 h) nella
   ricerca del preriscaldo. Accettabile con una chiamata al minuto; la libreria blocca il
   chiamante per quel tempo, il programma principale ne tiene conto (es. buffer seriali).
3. Helper multi-zona `smart_thermal_group` (§13) e uso diretto della potenza misurata.
4. Verifica sull'impianto reale della durata dell'impulso e della taratura di `h_cut`
   con le sonde di mandata e ritorno.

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
| Override | forzatura, override di setpoint, assenza, vacanza | in più l'impulso "scalda termosifoni" (§9.6) e l'ingresso `t_return` |
