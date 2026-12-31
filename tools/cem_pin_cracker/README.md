# CEM PIN Kurtarma — Teensy VC1 Modülü

Bu klasör, [`vtl/volvo-cem-cracker`](https://github.com/vtl/volvo-cem-cracker) projesinin host kontrollü bir türevini ve Windows arayüzüne bağlanan seri protokolün kaynak firmware'ini içerir. **EEPROM dökümünden çevrimdışı PIN hesaplamaz.** CEM'in fiziksel CAN yanıt zamanlamasını ölçer; DiCE veya başka bir J2534 adaptörü tek başına bu işlemi yapamaz.

## Doğrulama durumu ve kapsam

- Upstream kaynak `2d5de865d21094889a6c1c689797d5a636e909fc` commit'ine sabitlenmiştir. `upstream/volvo-cem-cracker.ino` dosyasının beklenen SHA-256 değeri `173FFAB8FCE2EEE171E19EB8ACEA2945ECA7FF8B69350DDF4F7115FAD187779D` olup generator farklı bir kaynağı değiştirmeyi reddeder.
- Yalnızca upstream'in [`cem_params` tablosundaki](upstream/volvo-cem-cracker.ino) CEM parça numaraları ve ayarları esas alınır. Upstream P1 ve belirtilen P2 modellerini kapsar; **P3 desteklenmez.** Model yılı tek başına uyumluluk kanıtı değildir; firmware tarafından okunan parça numarası tabloda yoksa `UNKNOWN_CEM` ile durulur.
- P2 CEM-L'nin DIM olmadan bench bağlantısı için upstream'teki `CEM_PN_AUTODETECT` ayarının incelenmesi gerekir. Erken P2 CEM-B desteği upstream dokümanında henüz genel olarak doğrulanmış sayılmamalıdır.
- Generator bütünlük kontrolü yapılabilir; ana C++ sunucusu başarıyla derlenmiş ve `volvo_diag_server.exe --selftest` çıktısında **`ALL_SELFTESTS_PASSED`** sonucunu vermiştir. Bu selftest kapsamı VC1 seri olay korumalarını da içerir. **Teensy firmware derlemesi ve fiziksel PIN kurtarma bu ortamda doğrulanmamıştır.** Arayüz veya selftest başarısı, gerçek araçta PIN bulunduğu anlamına gelmez.
- Anahtar/transponder eşleştirme, immobilizer eşitleme ve ESL/SCL yazma bu modülün parçası değildir.

## Gerekli donanım

- Teensy 4.x (`__IMXRT1062__` zorunludur), HS/MS-CAN transceiver'ları ve upstream'in [`doc/schematic.png`](upstream/doc/schematic.png) şemasına uygun bağlantılar.
- CEM yanıtını ölçen **CAN-RX hattının ayrıca Teensy dijital pin 2'ye bağlanması zorunludur.** Bu bağlantı olmadan zamanlama ölçümü çalışmaz.
- Varsayılan `CALC_BYTES=3` üç baytı zamanlamayla hesaplar. **Dijital pin 3 GND'ye çekilirse iki bayt hesaplanır** ve kalan baytlar denetimli denenir. `CALC_BYTES=1` host modunda kabul edilmez.
- LCD bağımsız kullanım için isteğe bağlıdır. Fiziksel iptal girişi upstream'te dijital pin 14'tür.

Motor kapalı, kontak Konum II ve uygun akü desteği olmadan işlem başlatılmamalıdır. Upstream `0xFF 0x86` programlama modunu ve `0xFF 0xC8` resetini **tüm ECU'lara yayınlar**. Yalnızca sahibi olduğunuz veya açık yetkiniz olan araçta, üretici servis güvenlik koşullarına uygun şekilde kullanın. Başka CAN işlemiyle eşzamanlı çalıştırmayın.

## Firmware üretme ve derleme

Bu klasörde çalıştırın:

```bat
py -3 build_firmware.py --check
```

Değişiklik sonrasında çıktıyı yeniden üretmek için `py -3 build_firmware.py` kullanın. Çıktı doğrudan düzenlenmemelidir:

```text
generated/volvo_cem_cracker_host/volvo_cem_cracker_host.ino
```

Arduino/Teensyduino ortamında `FlexCAN_T4` ve `LiquidCrystal` kütüphaneleri gerekir. Uyumlu Teensy board paketi ve bu kütüphaneler kuruluysa Teensy 4.0 için örnek derleme komutu:

```bat
arduino-cli compile --fqbn teensy:avr:teensy40 generated/volvo_cem_cracker_host
```

`arduino-cli` ve Teensy toolchain'i bu bilgisayarda bulunmadığından bu komut burada çalıştırılmamıştır. Araç bağlantısından önce firmware'i derleyip karta yüklemek, bağlantıları şemayla doğrulamak ve kartın seri portunu belirlemek kullanıcının sorumluluğundadır. Yükleme için kendi portunuzu seçin; belgelenmemiş bir porta otomatik yazma yapılmaz.

## Arayüzden kullanım

1. Teensy'yi USB ile bağlayın ve **her yeni oturumdan önce kartı resetleyin**. Başka seri terminalin portu kullanmadığından emin olun.
2. Ana arayüzde **5. sekme → CEM PIN Kurtarma (Teensy VC1 · P1 / P2)** bölümünü açın.
3. **Portları Yenile** ile Teensy'nin `COM1..COM256` biçimindeki seri portunu seçin; yetki, tüm ECU yayınları ve J2534 oturumunun kapatılması onayını işaretleyin.
4. **PIN Kurtarmayı Başlat** düğmesine basın. Başlatma CFE çalışanını durdurur ve J2534 oturumunu kapatır; SBL ve PIN kurtarma eşzamanlı çalışamaz. Sunucu tarafında diğer araç işlemleri de VC1 oturumu sırasında kilitlenir.
5. Süre ve ilerlemeyi panelden izleyin. **Güvenli İptal**, `ABORT` gönderir; firmware'in ECU programlama modundan çıktığını bildirmesini bekler. Portu veya kabloyu çekmek güvenli çıkışın kanıtı değildir.

Seri bağlantı `115200 8N1` kullanır. Firmware host komutu gelmezse üç saniyelik ARM penceresinden sonra upstream'in bağımsız davranışına geçebilir; arayüz kontrolü için `ARMED` yanıtı zorunludur.

- `@VC1_FOUND` yalnızca **adaydır** ve PIN alanlarına aktarılmaz.
- PIN yalnızca upstream'in CEM `0x50 B9 00` doğrulamasından sonra gönderdiği `@VC1_VERIFIED` ile altı BCD baytı olarak kabul edilir ve mevcut PIN alanlarına aktarılır.
- `@VC1_EXITED` alınmadan ECU reset/programlama çıkışı doğrulanmış veya işlem başarılı sayılmaz. `EXIT_NOT_CONFIRMED` durumunda aracın ECU durumunu kontrol etmeden başka CAN işlemi başlatmayın.
- Üç bayt modu için upstream tipik olarak yaklaşık 10–20 dakika bildirir; **bu süre garanti değildir.** İki bayt modu **18–20 saat veya daha uzun** sürebilir; host üst zaman sınırı 26 saattir. Sonuç, başarı veya süre arayüzde uydurma demo verisiyle gösterilmez.

## API ve lisans

Yerel sunucu `/api/cem_cracker_ports`, `/api/cem_cracker_start`, `/api/cem_cracker_status` ve `/api/cem_cracker_stop` endpoint'lerini sağlar. Başlatma için açık `confirm: true` ve geçerli seri portu zorunludur. Bu testlerde gerçek cihaz yerine yalnızca sistemde bulunmadığı doğrulanan boş COM kullanılmalıdır.

Firmware, upstream GPL v3 kodunun değiştirilmiş türevidir; [`LICENSE`](LICENSE) bu klasörde sağlanır ve `Volvo PassThru CEM` açık kaynak deposu da `GPL-3.0` altında dağıtılır. Upstream kaynak, copyright bildirimleri ve [`upstream/README.md`](upstream/README.md) korunmuştur. Ana C++ sunucusuna GPL kaynak kodu kopyalanmamıştır; sunucu yalnızca `@VC1_*` metin olayları ve kısa ASCII komutlarıyla seri köprü kurar.
