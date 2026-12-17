# STL Splitter – scomposizione in parti con pin di giunzione

Prende un modello STL (anche OBJ / 3MF / PLY), lo taglia in più parti e aggiunge
automaticamente i **pin di giunzione** sulle facce di taglio, così puoi stampare
le parti separatamente e riassemblarle allineate.

## Installazione (una volta)

```bash
cd stl-splitter
uv venv .venv && uv pip install --python .venv/bin/python -r requirements.txt
```

## Interfaccia grafica

Doppio clic su **`Avvia STL Splitter.command`** (oppure `.venv/bin/python gui.py`):
si apre il browser su `http://127.0.0.1:8780` con l'anteprima 3D.

1. Trascina un file STL / OBJ / 3MF nella finestra.
2. Aggiungi i tagli con i pulsanti **X / Y / Z** e spostali col cursore, oppure premi
   **Calcola tagli automatici per il piatto** dopo aver scelto la stampante.
   Il taglio selezionato si può inclinare e si sposta con un **doppio clic** sul modello.
   - **Tagliare solo una parte (es. una gamba sola):**
     1. aggiungi un taglio e fai doppio clic sul modello all'altezza dove vuoi tagliare;
     2. premi **🖱 Seleziona la zona da tagliare col mouse**: la vista si mette perpendicolare al
        piano e mostra la sezione del modello (in arancione);
     3. **trascina** un riquadro attorno al pezzo da staccare (rotella = zoom, tasto destro = sposta,
        *Guarda dall'altro lato* se serve), poi **Fine** o Esc.

     Con *Cosa staccare = Il pezzo intero che attraversa la zona* (predefinito) il piano taglia solo
     dentro la zona e si stacca tutto il pezzo che la attraversa (la gamba col piede), mentre il resto
     rimane unito. *Lato da staccare = Auto* sceglie da solo il lato giusto; puoi forzarlo con +/−.
     In alternativa *Solo il volume del riquadro* stacca solo il materiale dentro il parallelepipedo
     (con profondità regolabile). Le misure della zona si possono anche correggere a mano.
     Se il taglio interessa anche materiale fuori dalla zona compare un avviso.
3. Scegli il tipo e le misure dei pin, poi **Scomponi**.
4. Controlla la vista esplosa (cursore *Esplosione*), scarica le singole parti o tutto in ZIP.
   I file vengono salvati anche in `output/<nome>_parti/` (pulsante *Apri cartella*).

Il server ascolta solo su 127.0.0.1 (non è raggiungibile da altri computer). Il visualizzatore 3D
carica three.js da internet (cdn.jsdelivr.net), quindi serve una connessione.

## Uso da riga di comando

```bash
# Mostra dimensioni e coordinate del modello
.venv/bin/python stl_splitter.py modello.stl --info

# Taglia automaticamente perché ogni parte stia nel piatto (es. Bambu P1S 256x256x256)
.venv/bin/python stl_splitter.py modello.stl --bed 256 256 256

# Taglio a metà altezza
.venv/bin/python stl_splitter.py modello.stl --cut-z 50%

# Tagli in posizioni precise (mm, coordinate del modello) + 3 parti uguali lungo X
.venv/bin/python stl_splitter.py modello.stl --cut-z 40 85 --split-x 3

# Piano inclinato: punto (0,0,50) e normale (1,0,1)
.venv/bin/python stl_splitter.py modello.stl --plane 0 0 50 1 0 1
```

Le opzioni si possono combinare; `--help` le elenca tutte.

## Tipi di pin (`--pins`)

| Modalità | Cosa fa | Quando usarla |
|---|---|---|
| `separate` (default) | Fori ciechi su **entrambe** le facce + file con i pin da stampare a parte | La più robusta: le facce restano piane (ottime da appoggiare sul piatto), i pin stampati sdraiati sono resistenti |
| `integrated` | Pin sporgente su una parte, foro sull'altra | Niente pezzi sciolti, ma la faccia col pin non può stare sul piatto |
| `none` | Solo tagli | Incollaggio diretto |

Parametri principali:

- `--pin-d 5` diametro pin (mm), `--pin-len 12` lunghezza totale
- `--clearance 0.15` gioco **radiale** pin/foro: aumentalo (0.2–0.25) se i pin entrano troppo duri, riducilo per un incastro più serrato
- `--wall 1.6` parete minima attorno ai fori (le zone troppo sottili vengono saltate con un avviso)
- `--max-pins 4`, `--area-per-pin 1500`: il numero di pin cresce con la superficie di contatto; oppure fissalo con `--pins-per-face N`
- `--orient` ruota ogni parte appoggiando sul piatto la faccia di taglio più grande

Suggerimento: con `--pin-d 1.75 --clearance 0.1` puoi usare spezzoni di filamento come pin.

## File prodotti (cartella `<nome>_parti/`)

- `parte_01.stl`, `parte_02.stl`, … – le parti, appoggiate su Z=0
- `pin_singolo.stl` e `pin_tutti_xN.stl` – i pin (modalità `separate`), con un 10% di scorta
- `anteprima_esplosa.glb` – vista esplosa colorata (si apre con Anteprima / Quick Look su Mac)
- `report.json` – dimensioni, volumi, quale parte si unisce a quale e con quanti pin

## Come lavora

1. Ripara la mesh (vertici duplicati, normali, piccoli buchi) e la converte in solido con *manifold3d*.
2. Esegue tutti i tagli; i pezzi scollegati prodotti da un taglio diventano parti separate.
3. Per ogni coppia di parti che si toccano su un piano, calcola la zona di contatto e la
   restringe a dove il foro ha parete laterale e fondo sufficienti (controllando la sezione a più profondità).
4. Distribuisce i pin uniformemente nella zona utile e sottrae/aggiunge i solidi (fori con imbocco svasato, pin smussati).

## Limiti noti

- Pareti molto sottili (vasi, gusci < ~8 mm) non hanno spazio per i pin: vedrai un avviso; incolla o usa pin più piccoli.
- L'unità di misura è assunta in mm.
- La mesh di ingresso deve essere un solido chiuso (o quasi): se non lo è, ripararla prima nello slicer.
