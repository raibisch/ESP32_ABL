
# ABL-Wallbox Web-App

Dieses Projekt ermöglicht die Steuerung und Überwachung von ABL-Ladestationen (eMH1 und eMH2) über eine Browseroberfläche sowie eine REST-Schnittstelle für Hausautomatisierungssysteme. Eine separate Smartphone-App wird nicht benötigt.

## Hauptfunktionen

* **Überwachung & Steuerung:** Anzeige von Status, Ladestrom, Leistung, Energiemenge und Ladedauer im Browser.
* **Leistungsanpassung:** Direkte Vorgabe von Ladestrom (Imax pro Phase) und Gesamtleistung (Pmax über alle Phasen), inklusive Schnellwahltasten.
* **§ 14a EnWG Dimmung:** Begrenzung der Ladeleistung auf 4,2 kW per HTTP-Befehl oder über einen digitalen Schalteingang.
* **Systemverwaltung:** Speichern von WLAN- und Konfigurationsdaten, Ereignisprotokoll, Gesamtzähler im Flash-Speicher sowie drahtlose Firmware-Updates (OTA).

## Unterstützte Wallboxen & Messung

* **Mit integriertem Stromsensor:** Ältere eMH1-Modelle (11 kW), eMH1 (22 kW) sowie eMH2 (22 kW im Standalone-Betrieb) berechnen die Leistung direkt aus den gemessenen Phasenströmen.
* **Ohne Stromsensor:** Neuere 11-kW-Modelle der eMH1 (ab Q2 2021) nutzen eine virtuelle Leistungsberechnung anhand hinterlegter Referenzwerte.

## Hardware & Anschluss

* **Waveshare-Modul:** Das ESP32-S2/S3 RS485-Modul bietet eine fertige Lösung ohne Lötarbeiten. Für die § 14a-Begrenzung am S3-Modul wird GPIO_01 (gelb) mit GND (schwarz) verbunden.
* **ESP32-S2 mini:** Kostengünstiger Aufbau in Kombination mit einem separaten MAX485-Pegelwandler.
* **Modbus-Verkabelung:** Die RS485-Leitungen A und B werden an Pin 1 und Pin 2 der linken RJ45-Buchse der Wallbox angeschlossen.

## Einrichtung & Konfiguration

1. **Software aufspielen:** Projekt mit PlatformIO kompilieren (inklusive Dateisystem-Image für den Ordner `data`) oder die vorkompilierte Firmware per `esptool.py` flashen.
2. **Erste Verbindung:** Mit dem WLAN-Access-Point `ESP_ABL_AP` verbinden und im Browser die Adresse `192.168.4.1` aufrufen.
3. **Parameter anpassen:** Unter *Setup -> Config-Data* WLAN-Zugangsdaten, Netzspannung, Phasenanzahl und Stromlimits ohne Anführungszeichen eintragen und jede Zeile mit einem Semikolon abschließen.

## Anleitung: § 14a EnWG-Begrenzung (4,2 kW) nutzen

Die Leistungsbegrenzung auf 4,2 kW lässt sich auf zwei Arten aktivieren: über einen physischen Schalteingang (Hardware) oder per HTTP-Befehl über das Netzwerk (Software).

### 1. Steuerung per Hardware-Eingang (für Relais / Steuerboxen)

Diese Methode eignet sich für den direkten Anschluss an einen potenzialfreien Kontakt (Relais) einer Steuerbox des Netzbetreibers:

* **Waveshare ESP32-S3 RS485:** Nutze den kleinen 4-poligen IO-Stecker unterhalb des USB-Anschlusses.
  * **Limit aktiv (4,2 kW):** `GPIO_01` (gelbes Kabel) mit `GND` (schwarzes Kabel) verbinden.
  * **Limit inaktiv (Normalbetrieb):** Verbindung trennen (offener Kontakt).
* **Waveshare ESP32-S2 RS485:** Die Funktion ist hier ab Werk vorkonfiguriert und direkt einsatzbereit.
* **Andere ESP32-Boards:** Bei eigener Hardware muss vor dem Kompilieren in der Datei `platformio.ini` der gewünschte Pin über die Variable `PAR14LIMIT_GPIO` definiert werden.

### 2. Steuerung per Web-API (Software / Smart Home)

Wenn ein Energiemanagementsystem (EMS) oder Home Assistant die Dimmung steuert, erfolgt die Umschaltung per HTTP-GET-Aufruf im lokalen Netzwerk (ersetze `<deine-ip>` durch die IP-Adresse des ESP32):

* **Limit auf 4,2 kW aktivieren:**
  ```text
  http://<deine-ip>/fetch?pmax=4200
  ```
* **Limit wieder aufheben (Beispiel für 11-kW-Wallbox):**
  ```text
  http://<deine-ip>/fetch?pmax=11000
  ```

### Wichtiger Hinweis zur Konfiguration

Damit die Umrechnung auf 4,2 kW korrekt arbeitet, muss unter **Setup -> Config-Data** die richtige Phasenanzahl eingestellt sein (z. B. `varABL_i_Phase_count = 3;` für dreiphasiges Laden). Die Software rechnet die 4.200 Watt automatisch auf den passenden ganzzahligen Ladestrom (`Imax`) pro Phase herunter – bei 3 Phasen und 230 V entspricht das dem Mindestladestrom von **6 A**.

## REST-Schnittstelle (Web-API)

* **Daten abrufen:** Über `/fetch` (kommagetrennt), `/fetchkv` (Schlüssel-Wert-Paare) oder `/fetchjson` (JSON-Format) lassen sich aktuelle Messwerte und der Ladestatus auslesen.
* **Werte setzen:** Mit `/fetch?imax=8` wird der Strom in Ampere (6 bis 16 A) und mit `/fetch?pmax=4200` die maximale Gesamtleistung in Watt vorgegeben.

## Lizenz

Das Projekt steht unter der **EUPL-1.2** (European Union Public License).

