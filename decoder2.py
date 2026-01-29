import re  # regex na parsovani hex vstupu bez random znaku
from typing import List, Tuple  # jen pro citelnost kodu

# pip install pyserial prometheus-client gurux-dlms
import serial  # knihovna pro seriovou komunikaci
import sys  # pristup ke stderr/stdout pro chybove hlasky
from prometheus_client import Gauge, start_http_server  # Prometheus exporter

#gurux_dlms knihovna  ktera parsuje DMLS/COSEM data a prevadu je na python hodnoty
from gurux_dlms import GXByteBuffer  # gurux buffer pro DLMS data
from gurux_dlms.GXDLMSSettings import GXDLMSSettings  # nastaveni DLMS stacku
from gurux_dlms.enums import Command, DataType  # konstanty DLMS (prikazy, dat. typy)
from gurux_dlms.internal._GXCommon import _GXCommon  # pomocne funkce pro AXDR
from gurux_dlms.internal._GXDataInfo import _GXDataInfo  # metadata pro dekodovani hodnot

PORT = "COM5"  # seriovy port
BAUD = 115200  # rychlost linky
PROM_PORT = 8000  # port pro Prometheus exporter

# Mapa OBIS -> (popisek, jednotka) pro tisk; abych to mohl vypsat jako clovek
OBIS_INFO = {  # dat, typ dict = slovnik
    "0.0.42.0.0.255": ("COSEM logical device name", ""),  # identifikace zarizeni
    "0.2.25.9.0.255": ("Push setup schedule 2", ""),  # konfigurace push
    "0.0.96.1.0.255": ("Serial number", ""),  # seriove cislo
    "0.0.96.3.10.255": ("Disconnect status", ""),  # stav odpojeni
    "0.0.17.0.0.255": ("Power limiter value", "W"),  # limit vykonu
    "0.1.96.3.10.255": ("Relay 1 status", ""),  # stav rele 1
    "0.2.96.3.10.255": ("Relay 2 status", ""),  # stav rele 2
    "0.3.96.3.10.255": ("Relay 3 status", ""),  # stav rele 3
    "0.4.96.3.10.255": ("Relay 4 status", ""),  # stav rele 4
    "0.5.96.3.10.255": ("Relay 5 status", ""),  # stav rele 5
    "0.6.96.3.10.255": ("Relay 6 status", ""),  # stav rele 6
    "0.0.96.14.0.255": ("Active tariff", ""),  # aktivni tarif
    "1.0.1.7.0.255": ("P+ total", "W"),  # celkovy aktivni vykon
    "1.0.21.7.0.255": ("P+ L1", "W"),  # aktivni vykon L1
    "1.0.41.7.0.255": ("P+ L2", "W"),  # aktivni vykon L2
    "1.0.61.7.0.255": ("P+ L3", "W"),  # aktivni vykon L3
    "1.0.2.7.0.255": ("P- total", "W"),  # celkovy dodavany vykon
    "1.0.22.7.0.255": ("P- L1", "W"),  # dodavany vykon L1
    "1.0.42.7.0.255": ("P- L2", "W"),  # dodavany vykon L2
    "1.0.62.7.0.255": ("P- L3", "W"),  # dodavany vykon L3
    "1.0.1.8.0.255": ("E+ total", "Wh"),  # spotreba celkem
    "1.0.1.8.1.255": ("E+ T1", "Wh"),  # spotreba T1
    "1.0.1.8.2.255": ("E+ T2", "Wh"),  # spotreba T2
    "1.0.1.8.3.255": ("E+ T3", "Wh"),  # spotreba T3
    "1.0.1.8.4.255": ("E+ T4", "Wh"),  # spotreba T4
    "1.0.2.8.0.255": ("E- total", "Wh"),  # dodavka celkem
    "0.0.96.13.0.255": ("Message text", ""),  # textova zprava
}  # konec mapy OBIS, zahrnuty pouze relevantni hodnoty

DLMS_SETTINGS = GXDLMSSettings(True, None)  # gurux DLMS nastaveni 1) ze je to klient 2) bez sifrovani 

_gauge_cache = {}  # cache Prometheus metrik podle nazvu, pro ted prazdny slovnik v programu tvar  "dlms_1_0_1_7_0_255_w": <Gauge>,
_metric_meta = {}  # metadata pro souhrn (nazev -> (ln, label, unit)), prazdny slovnik, poydeji v programu tvar "dlms_1_0_1_7_0_255_w": ("1.0.1.7.0.255", "P+ total", "W"),
_summary_printed = False  # hlida jestli je jednou na uvod vztisklej debug souhrn


def _normalize_unit(unit: str) -> str:  # preklopime jednotku na bezpecny suffix (bez mezer mala pismena)
    if not unit:   # pokud neni jednotka tak vrat nic
        return "none" 
    u = unit.lower() # prevedeme na mala pismena
    if u in ("w", "wh", "v", "a", "kwh"):
        return u # bez upravy pro bezpecne jednotky
    cleaned = re.sub(r"[^a-z0-9]+", "", u) # najdi všechny sekvence znaků, které nejsou malé písmeno nebo číslo
    return cleaned if cleaned else "none"

def _metric_name_from_ln(ln: str, unit: str) -> str:  # Slozi stabilni a "Prometheus-safe" nazev metriky z OBIS (LN) a jednotky:
    unit_norm = _normalize_unit(unit) #navrat z fce _normalize_unit
    ln_part = ln.replace(".", "_") # - tecky v LN nahradi podtrzitky
    name = f"dlms_{ln_part}_{unit_norm}" # slozime jmeno metriky do stringu
    return name.lower() # prevedeme na mala pismena

def _decode_ascii(data: bytes) -> str:  # prevod bytu na ASCII/hex ascii u zpravy pro uzivatele nebo ser. c.
    if not data:  # prazdny vstup
        return ""  # vratime prazdny retezec
    if all(32 <= b <= 126 for b in data):  # kontrola tisknutelnych znaku
        return data.decode("ascii")  # vratime text
    return data.hex().upper()  # jinak hex velkymi pismeny

# Z bufferu (GXByteBuffer) precte jednu AXDR/DLMS hodnotu, posune pozici v bufferu a vrati ji jako Python typ (cislo/text/hex).
def _parse_axdr_value(buff: GXByteBuffer):  # dekodovani jedne AXDR hodnoty
    info = _GXDataInfo()  # info objekt pro gurux zda je cely objekt precteny
    val = _GXCommon.getData(DLMS_SETTINGS, buff, info)  # dekodujeme data ctu head byte a podle toho bere dalsi
    if not info.complete:  # kontrola dokonceni
        raise ValueError("DLMS value not complete")  # chyba kdyz chybi data

    if hasattr(val, "value"):  # nekdy je hodnota zabalena
        val = val.value  # rozbalime
    if isinstance(val, GXByteBuffer):  # pokud je to buffer
        val = val.array()  # vezmeme raw pole
    if isinstance(val, (bytes, bytearray)):  # pokud jsou to bytes
        return _decode_ascii(bytes(val))  # prekodujeme na ASCII/hex
    return val  # jinak vratime hodnotu


def parse_push_frame(raw: bytes) -> List[Tuple[str, object]]:  # dekodovani push notifikace
    """Parse DLMS/COSEM data-notification payload."""  # docstring
    if not raw or raw[0] != Command.DATA_NOTIFICATION:  # kontrola typu ramce
        raise ValueError("Not a data-notification frame")  # chyba kdyz neni
    if len(raw) < 7:  # minimalni delka
        raise ValueError("Frame too short")  # kratky ramec

    idx = 1  # preskocime command byte
    idx += 4  # long invoke id
    idx += 1  # date/time flag (nepouzito)

    buff = GXByteBuffer(raw[idx:])  # zbytek ramce do bufferu

    if buff.getUInt8() != DataType.STRUCTURE:  # ocekavany tag STRUCTURE
        raise ValueError("Unexpected body tag")  # chyba pri jinem tagu
    if buff.getUInt8() != 2:  # pocet prvku ve structure
        raise ValueError("Unexpected body element count")  # chyba pri jinem poctu
    if buff.getUInt8() != DataType.ENUM:  # dalsi byte musi byt ENUM
        raise ValueError("Missing notification enum")  # chyba kdyz chybi
    buff.getUInt8()  # preskocime hodnotu enumu

    if buff.getUInt8() != DataType.ARRAY:  # dalsi byte musi byt pole
        raise ValueError("Missing values array")  # chyba kdyz neni
    declared_count = _GXCommon.getObjectCount(buff)  # pocet prvku v poli

    def _resync_error(reason: str, pos_before: int) -> bool:  # pomocna resync funkce
        data = buff.array()  # raw data pro hledani dalsi struktury
        found = None  # index nove struktury
        for i in range(pos_before + 1, buff.size - 1):  # hledame v payloadu
            if data[i] == DataType.STRUCTURE and 2 <= data[i + 1] <= 6:  # nasli jsme dalsi strukturu
                found = i  # ulozime pozici
                break  # koncime hledani
        skipped = bytes(data[pos_before - 1 : found]) if found else bytes(  # bajty ktere preskocime
            data[pos_before - 1 :]
        )  # konec vyberu bajtu
        print(  # vytiskneme varovani
            f"WARNING: {reason} at pos {buff.position}, skipped {len(skipped)} bytes: {skipped.hex(' ')}",
            file=sys.stderr,
        )  # konec tisku
        if found is None:  # nenasli jsme dalsi strukturu
            return False  # neni kam skočit
        buff.position = found  # nastavime novou pozici
        return True  # pokracujeme dal

    parsed = []  # sem ukládáme dekódované dvojice
    while buff.position < buff.size:  # iterace pres vsechny polozky
        if declared_count and len(parsed) >= declared_count:  # kdyz uz mame vsechny
            break  # koncime
        pos_before = buff.position  # ulozime start pozici polozky
        tag = buff.getUInt8()  # prvni byte polozky
        if tag != DataType.STRUCTURE:  # neocekavany tag
            if not _resync_error(f"unexpected tag {tag}", pos_before):  # zkusime doskok
                break  # koncime kdyz neni kam
            continue  # jinak jedeme dal

        elem_count = buff.getUInt8()  # pocet prvku ve strukture
        if elem_count < 2 or elem_count > 6:  # mimo podporovany rozsah
            if not _resync_error(f"unsupported structure size {elem_count}", pos_before):  # resync
                break  # konec kdyz nic nenajdeme
            continue  # pokracujeme na dalsi polozku

        if buff.size - buff.position < 9:  # kontrola minimalniho mista pro class+ln+attr
            print(  # varovani o utnutem ramci
                f"WARNING: truncated structure at pos {pos_before}, stopping",
                file=sys.stderr,
            )  # konec tisku
            break  # koncime

        data_index = None  # implicitne zadny data index
        try:  # blok na odchyt chyb pri dekodovani polozky
            if elem_count in (2, 3):  # kratky format
                class_id = buff.getUInt16()  # cislo tridy
                ln_bytes = bytes(buff.getUInt8() for _ in range(6))  # logicky nazev v bytech
                attr_id = buff.getUInt8()  # cislo atributu
                if elem_count == 3:  # kdyz je pritomen data index
                    data_index = _parse_axdr_value(buff)  # precteme index
                value = _parse_axdr_value(buff)  # precteme hodnotu
            else:  # delsi format 4-6 prvku
                class_id = buff.getUInt16()  # cislo tridy
                ln_bytes = bytes(buff.getUInt8() for _ in range(6))  # logicky nazev v bytech
                attr_id = buff.getUInt8()  # cislo atributu
                remaining = elem_count - 3  # kolik prvku zbyva
                extras_count = max(0, remaining - 1)  # kolik extra poli pred hodnotou
                extras = []  # seznam extra poli
                for _ in range(extras_count):  # precteme kazde extra pole
                    extras.append(_parse_axdr_value(buff))  # ulozime do seznamu
                value = _parse_axdr_value(buff)  # posledni pole je hodnota
                if extras:  # pokud mame extra
                    data_index = extras[0]  # prvni bereme jako data index
        except Exception as err:  # zachytime vsechny chyby dekodovani
            if not _resync_error(f"parse error {err}", pos_before):  # zkusime doskok
                break  # kdyz neni kam, koncime
            continue  # preskocime na dalsi polozku

        ln = _GXCommon.toLogicalName(bytearray(ln_bytes))  # prehodime LN na retezec
        label, unit = OBIS_INFO.get(ln, (ln, ""))  # najdeme popisek a jednotku
        parsed.append((label, value, unit, ln, class_id, attr_id))  # ulozime vysledek

    present_lns = {ln for (_, _, _, ln, _, _) in parsed}  # LN ktere uz mame
    payload = buff.array()  # surovy payload pro heuristiku

    def _ln_to_bytes(ln_str: str) -> bytes:  # prevod LN stringu na byty
        return bytes(int(part) & 0xFF for part in ln_str.split("."))  # slozeni bytu

    for ln, (label, unit) in OBIS_INFO.items():  # projdeme vsechny ocekavane OBIS
        if ln in present_lns:  # kdyz uz je pritomen
            continue  # preskocime
        needle = _ln_to_bytes(ln)  # vzor bytu LN
        for idx in range(len(payload) - len(needle) - 6):  # hledame vzor v payloadu
            if payload[idx : idx + len(needle)] != needle:  # nesedi -> dal
                continue  # pokracujeme
            pos = idx + len(needle)  # posun za LN
            if pos + 2 >= len(payload):  # musi byt misto na attr a tag
                continue  # dal
            attr_id = payload[pos]  # atribut
            tag = payload[pos + 1]  # tag hodnoty
            pos += 2  # posun ukazatele
            val = None  # defaultne nic
            if tag == DataType.UINT32:  # 4B unsigned
                if pos + 4 <= len(payload):  # kontrola rozsahu
                    val = int.from_bytes(payload[pos : pos + 4], "big")  # prevod
            elif tag == DataType.UINT16:  # 2B unsigned
                if pos + 2 <= len(payload):  # kontrola rozsahu
                    val = int.from_bytes(payload[pos : pos + 2], "big")  # prevod
            elif tag == DataType.OCTET_STRING:  # byte pole
                if pos < len(payload):  # musi byt misto na delku
                    lnlen = payload[pos]  # delka pole
                    pos += 1  # posun
                    val = payload[pos : pos + lnlen]  # vybrana data
                    if isinstance(val, (bytes, bytearray)):  # kdyz je to bytes
                        val = _decode_ascii(bytes(val))  # prehodime na text/hex
            if val is not None:  # kdyz se povedlo dekodovat
                parsed.append((label, val, unit, ln, class_id, attr_id))  # ulozime
                present_lns.add(ln)  # oznacime jako pritomne
                break  # prestaneme hledat dalsi vyskyt

    cleaned = []  # seznam ocistenych hodnot
    for (name, val, unit, ln, cls, attr) in parsed:  # projdeme vsechny
        if name == ln and val in (None, [], "") and cls == 0:  # placeholder odstranime
            continue  # preskocime
        if ln not in OBIS_INFO:  # neznamy OBIS preskocime
            continue  # dal
        cleaned.append((name, val, unit, ln, cls, attr))  # jinak ponechame
    parsed = cleaned  # nahradime ocistenym seznamem

    if declared_count and len(parsed) != declared_count:  # kontrola poctu prvku
        print(  # varovani o rozdilu poctu
            f"WARNING: declared {declared_count} items, decoded {len(parsed)}",
            file=sys.stderr,
        )  # konec tisku

    return parsed  # vratime vysledek


def parse_line_to_bytes(line: str) -> bytes:  # prevod textoveho radku na byty
    """
    Convert incoming ASCII line to bytes.  # docstring radku
    - First try space/tab separated hex (tokens like '0F' or '0x0F').  # popis prvniho kroku
    - Fallback: pull every two-hex-digit sequence from the line (robust to noise).  # fallback popis
    """  # konec docstringu
    line = line.strip()  # odrizneme okrajove mezery
    if not line:  # prazdny radek
        raise ValueError("empty line")  # chyba

    def try_tokens(parts):  # pomocna funkce na ciste tokeny
        if parts and re.fullmatch(r"\d+", parts[0]):  # pokud prvni token vypada jako delka
            parts = parts[1:]  # preskocime ho

        cleaned = []  # seznam hex bytu jako text
        for tok in parts:  # projdeme vsechny tokeny
            if tok.lower().startswith("0x"):  # odstranime 0x prefix
                tok = tok[2:]  # sejmeme prefix
            if len(tok) == 0:  # prazdny token
                continue  # preskocime
            if len(tok) == 1:  # jeden znak
                tok = "0" + tok  # doplnime nulu
            if len(tok) > 2 and len(tok) % 2 == 0:  # delsi retezec sude delky
                cleaned.extend(tok[i : i + 2] for i in range(0, len(tok), 2))  # rozsekame po bajtech
            else:  # jinak
                cleaned.append(tok)  # jen pridame
        return bytes(int(t, 16) for t in cleaned)  # prekonvertujeme na byty

    parts = line.split()  # rozdelime podle whitespace
    try:  # pokus o primy prevod
        return try_tokens(parts)  # vratime vysledek
    except Exception:  # pokud to spadne
        pass  # pokracujeme na fallback

    pairs = re.findall(r"[0-9A-Fa-f]{2}", line)  # hledame vsechny dvojice hex znaku
    if pairs:  # kdyz jsme nejake nasli
        return bytes(int(p, 16) for p in pairs)  # vratime byty

    raise ValueError("invalid hex data")  # kdyz nic nevyhovuje


def main():  # vstupni funkce
    global _summary_printed  # budeme upravovat priznak pro souhrn
    try:  # pokus o otevreni portu
        ser = serial.Serial(PORT, BAUD, timeout=1)  # otevreme seriovy port
    except serial.SerialException as e:  # chyba pri otevreni
        print(f"ERROR: {e}", file=sys.stderr)  # vypis chyby
        return  # konec

    start_http_server(PROM_PORT)  # spustime Prometheus exporter
    print(
        f"Prometheus exporter listening on http://localhost:{PROM_PORT}/metrics",
        file=sys.stderr,
    )  # info o exportu

    print(f"Connected to {PORT} at {BAUD} baud", file=sys.stderr)  # info o pripojeni

    try:  # hlavni smycka
        while True:  # bezi donekonecna
            line = ser.readline().decode("ascii", errors="ignore").strip()  # precteme radek
            if not line:  # kdyz je prazdny
                continue  # cteme dalsi

            try:  # parsovani radku
                raw = parse_line_to_bytes(line)  # prevod na byty
                parsed = parse_push_frame(raw)  # dekodujeme push ramec
            except Exception as parse_err:  # odchyt chyby
                print(f"PARSE ERROR: {parse_err} | line={line!r}", file=sys.stderr)  # vypis chyby
                continue  # dalsi radek

            for (name, val, unit, ln, _, _) in parsed:  # projdeme hodnoty
                suffix = f" {unit}" if unit else ""  # jednotka pokud je
                print(f"{name}: {val}{suffix}")  # tisk hodnoty
                if isinstance(val, (int, float)):  # jen ciselne hodnoty exportujeme
                    metric_name = _metric_name_from_ln(ln, unit)  # slozime jmeno metriky
                    if metric_name not in _gauge_cache:  # novy gauge je potreba vytvorit
                        g = Gauge(metric_name, f"{name} ({ln})")  # zalozime Gauge
                        _gauge_cache[metric_name] = g  # ulozime do cache
                        _metric_meta[metric_name] = (ln, name, unit)  # metadata pro souhrn
                        print(
                            f"EXPORT: {metric_name} <= OBIS {ln} ({name}) unit={unit or 'none'}",
                            file=sys.stderr,
                        )  # info o vazbe metriky
                    _gauge_cache[metric_name].set(float(val))  # nastavime hodnotu

            if _metric_meta and not _summary_printed:  # vytiskneme souhrn jen jednou
                print("EXPORT SUMMARY:", file=sys.stderr)  # hlavicka souhrnu
                for mname, (ln, label, unit) in sorted(_metric_meta.items()):  # projdeme definovane metriky
                    print(
                        f"- {mname} <= OBIS {ln} ({label}) unit={unit or 'none'}",
                        file=sys.stderr,
                    )  # radek souhrnu
                _summary_printed = True  # dalsi souhrn uz netiskneme
            print()  # prazdny radek mezi ramci
    except KeyboardInterrupt:  # zachyt preruseni
        pass  # tiše ukoncime
    finally:  # zaverecny blok
        if ser.is_open:  # kdyz je port otevren
            ser.close()  # zavreme


if __name__ == "__main__":  # spousteci blok
    main()  # volani main
