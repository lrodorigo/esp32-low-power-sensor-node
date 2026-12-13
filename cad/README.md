# Case 3D — ESP32-C6 Low-Power Sensor Node

Modelli parametrici Build123d (`.py`), assiemi `.STEP` e file `.STL` già orientati sul piatto di stampa (**zero supporti**).

## Versioni disponibili

### v2 — Da finestra ultra-slim *Pebble* (`cad/stl_v2/`, consigliata)
* **Script:** `cad/esp32_c6_window_v2.py` · **Assieme:** `cad/esp32_c6_window_v2.step`
* **Dimensioni scatolina:** `37.7 × 25.1 × 77.9 mm` (retro piatto per biadesivo diretto sull'infisso, spigoli frontali `R = 5.5 mm`, tappo arrotondato `R = 2.2 mm` con click snap-fit).
* **Funzioni:**
  * Finestra `VEML7700` svasata a 45°, foro `LED1` (`Ø 1.9 mm` per spezzone di filamento PETG trasparente `1.75 mm`), feritoie a pillola per `SHT4x` + camino sul tappo.
  * Pulsante `BTN` (`SW3`) verticale ancorato in alto con punta e rombo tattile a 45° (LED sempre libero e visibile sotto); il micro-ponticello da `1 mm` alla punta evita i supporti e si stacca alla prima pressione.
  * Parete lato Hall (`U3`) assottigliata a `1.2 mm` con tacche di allineamento frontale e laterale.
  * Schiena interna con **doppio negativo cilindrico per le 2×AA** + canale centrale (`6.7 mm`) per l'**estrattore `pcb_pull_tab`**.
  * **Portamagnete gemello** (`22.0 × 25.1 × 12.0 mm`) per **3 magneti cilindrici al neodimio Ø 6 × 6 mm** montati in orizzontale, stessa profondità della scatolina e tappino a pressione sagomato a filo.
* **File STL pronti per lo slicer (`cad/stl_v2/`):**
  * `window_body.stl` — scatolina dritta sul fondo
  * `window_lid_print.stl` — tappo superiore già capovolto
  * `pcb_pull_tab_print.stl` — estrattore sdraiato di fianco (~2 min di stampa)
  * `magnet_holder_print.stl` — portamagnete in piedi sul lato chiuso (foro verticale)
  * `magnet_plug_print.stl` — tappino portamagnete

### v1 — Da muro con slitta a coda di rondine (`cad/stl/`)
* **Script:** `cad/esp32_c6_case.py` · **Assieme:** `cad/esp32_c6_case.step`
* **File STL (`cad/stl/`):** `case_body.stl`, `case_lid_print.stl`, `wall_mount_print.stl`.

---

## Impostazioni di stampa consigliate (FDM)

* **Materiale:** **PETG** o **ASA** bianco/chiaro (evitare PLA vicino a finestre/caloriferi e **mai** filamenti caricati carbonio/CF che attenuano l'antenna Wi-Fi 2.4 GHz).
* **Ugello:** `0.4 mm`, **`3–4` perimetri**, **supporti OFF** su tutti i pezzi.
* **Altezza layer:** `0.16 mm` (oppure `0.20 mm` con **Adaptive Layer Height** sul fondo e sul tappo arrotondato per avere curve lisce e zero scalettatura sul pulsante).

## Risoluzione difetti tipici del PETG

* **"Capelli" sottilissimi (*stringing*):**
  1. **Umidità (causa principale):** il PETG è molto igroscopico anche da bobina nuova — essiccare **4–6 ore a 60–65 °C**.
  2. **Temperatura ugello:** scendere di **5–10 °C** (es. `230–235 °C` invece di `245 °C`) verificando che l'adesione tra layer resti buona.
  3. **Slicer:** aumentare la velocità di **travel** (`200–300 mm/s`) e attivare **Wipe while retracting**.
  4. *(Sul pezzo già stampato, una passata rapida di 1 secondo con accendino o pistola ad aria calda elimina subito i filamenti residui.)*
* **"Cicatrice diagonale" sulle pareti curve (*Z-seam*):**
  * Sulle superfici arrotondate (`R = 5.5 mm`) la cucitura di cambio layer impostata su *Nearest* o *Aligned* tende a slittare creando una linea diagonale.
  * Impostare **Seam position → Back** (oppure dipingerla sul retro piatto dove va il biadesivo), attivare **Avoid crossing walls / perimeters** e, se supportato dallo slicer (OrcaSlicer / Bambu Studio / PrusaSlicer), attivare **Scarf joint seam**.

## Montaggio rapido (v2)
1. Premere una volta la linguetta `BTN` per staccare il micro-ponticello di stampa da `1 mm`.
2. Appoggiare il PCB con le 2×AA sull'estrattore `pcb_pull_tab` (gancio sotto `BT1`) e infilare tutto dritto dall'alto nel canale posteriore.
3. Chiudere il tappo superiore fino allo scatto (**click**); per riaprirlo al cambio batterie, fare leva con l'unghia nella fessurina laterale in alto e tirare la linguetta dell'estrattore.
4. Infilare i 3 magneti Ø `6 × 6 mm` nel portamagnete, chiudere col tappino a pressione e incollare entrambi i pezzi sull'infisso allineando le due tacchette frontali (`—  —`).
