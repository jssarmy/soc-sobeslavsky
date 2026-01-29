SOČ – Platforma pro sběr dat z chytrého elektroměru (XT211)

Tento repozitář obsahuje zdrojové kódy k praktické části práce SOČ zaměřené na sběr a zpracování (DLMS/COSEM) dat z chytrého elektroměru a přenos dat mezi moduly pomocí BLE.
## Obsah repozitáře
- `esp_1_final_github.ino` – firmware pro ESP #1 (BLE server + sběr dat z elektroměru a odesílání po BLE ve fragmentech)
- `esp_2_final_github.ino` – firmware pro ESP #2 (BLE client + příjem fragmentů a skládání kompletních rámců)
- `decoder2.py` – Python skript pro práci se surovými daty / dekódování

## Stručný popis funkce
ESP #1 čte data z elektroměru a odesílá je přes BLE v blocích (kvůli omezení velikosti BLE paketů/MTU).
ESP #2 bloky přijímá a znovu skládá do původních rámců.
decoder2.py interpretuje data přijatá na seriovém rozhraní a předává je na /metrics

## Poznámky k použití
- Kód je určen pro účely v rámci práce SOČ.
- Parametry (např. piny, BLE identifikace, porty) mohou vyžadovat úpravu podle konkrétního zapojení a použitého hardware.
