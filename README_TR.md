# R27 — Yapay zekâ kontrollü top-kiriş sistemi

[English](README.md) · [Lisanslar](LICENSING.md)

ESP32, servo ile eğilen kirişte 27 mm çaplı bilyeyi 125 mm hedefinde tutmaya çalışır. Jetson Nano üzerinde eğitilen küçük bir sinir ağı, öngörülü PID denetleyicisinin komutlarını öğrendi. Ekip ayrıca Sugeno tipi bulanık denetleyiciyi sınadı.

**20 saha koşusunun tamamında bilye ilk 5 saniyede ±5 mm bandına girdi. Son bölümdeki tutma ölçütünü yalnızca 3 koşu sağladı.** Ağ PID komutlarını yakından taklit etse de bilye sık sık dar bandın dışına çıktı.

[Dataset · CC BY 4.0](https://www.kaggle.com/datasets/eypdurmu/ogrenen-top-kiris-dengeleyici-r27) · [Kaggle notebook · v1](https://www.kaggle.com/code/eypdurmu/r27-top-kiris-pid-mlp-ve-bulanik-mantik) · [GitHub](https://github.com/eyupdrms/ai-ball-beam-control)

## Çevrimdışı çıkarım

Depo kökünde Python 3.10 veya üstünü kullanın. Çıkarım kodu standart kütüphaneyle çalışır. Örnek, hata, hız ve integral sıfırken tahmin edilen darbe farkını µs cinsinden yazdırır.
```sh
cd python
python -c "from control import MLP; print(MLP('Model_R27_V3_Backlash6_Pilot/weights.json')(0, 0, 0))"
cd ..
```
[Python denetleyicileri](python/) pilot algoritmalarını ve eğitilmiş parametreleri içerir. [Firmware](firmware/ESP32_R27/) dizininde saha kodu, denetleyici ve gömülü ağırlıklar bulunur. Özgün analiz için bağlantıdaki notebook’u, oturum kayıtları ve eğitim betikleri için veri setini kullanın.

## Donanım ve derleme

<img src="docs/rig.jpg" width="420" alt="R27 düzeneği">

```mermaid
flowchart TD
    A[VL53L0X] -->|I2C| B[Kalibre edilmiş konum]
    B --> C[Hata, hız, integral]
    C --> D[ESP32 MLP]
    D --> E[Darbe telafisi]
    E -->|PWM| F[Servo ve kiriş]
    F --> G[Bilye konumu]
    G --> A
```

Jetson Nano pilot koşularda seri bağlantı üzerinden kontrol ve kayıt işlemlerini yürüttü. Saha kodunda aynı model parametreleri [Weights.h](firmware/ESP32_R27/Weights.h) içinde bulunur.

VL53L0X, kiriş boyunca mesafeyi I²C üzerinden ölçer. ESP32, düzeneğin kalibrasyon noktaları arasında interpolasyon yapar, hızı tahmin eder ve servoyu 20 ms periyotlu PWM ile sürer. Saha koşularında kontrol çevrimi ESP32 üzerinde kapandı. Kamera yalnızca gözlem için kullanıldı.

ESP32 Dev Module için kodda SDA GPIO 21, SCL GPIO 22 ve servo sinyali GPIO 18 olarak atanmıştır. Servo ayrı bir 6 V kaynaktan beslendi. Servoya enerji vermeden önce ortak toprağı, sensör kartının gerilim uyumluluğunu ve mekanik hareket sınırlarını doğrulayın. Kalibrasyon ve darbe sınırları bu düzeneğe özgüdür.

**Bu yayın için ESP32 firmware’i yeniden derlenmedi.** Aşağıdaki komutlar yerel derleme içindir.
```sh
arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core install esp32:esp32@3.3.12 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli lib install VL53L0X@1.3.1
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/ESP32_R27
```
Kodu uyumlu bir test kartına yükledikten sonra seri terminali 115200 baud ve satır sonu karakteriyle açın. Servo beslemesi kesikken sensör okumalarını kontrol edin. Bu düzenekte hedef, 169 mm ham mesafeye karşılık gelir. Kart boşta iken `M,0,0,0` komutuyla hareket oluşturmadan model kararını inceleyin.

Doğrulanmış düzenekte `LOCAL`, geçerli sensör ölçümüyle yerel çevrimi başlatır. `STOP` önce nötr konumda frenleme, ardından sinyalin kesilmesini ister. Bağımsız güç kesme anahtarını erişilebilir tutun. Firmware sensör verisinin güncelliğini ve komut zamanlamasını izler. Boş kiriş de geçerli mesafe ölçümü üretebilir.

## Kontrol yöntemleri

- **PID** hata e = 125 − x (mm), hız v (mm/s, sensörden uzaklaşma pozitif) ve integral J (mm·s) kullanır. Hıza bağlı türev ölçeklemesi öncesinde kazançlar Kp = 0,33, Ki = 0,012 ve Kd = 0,13 değerindedir. Öğretmen denetleyici hareketi 0,23 s ileriye öngörür ve türev etkisini hesaba katarak etkin öngörü süresini kısaltır. J değerini ±24 ile sınırlar ve doyum yönünde birikimi engeller.
- **MLP** e, v ve J değerlerini eğitim istatistikleriyle standartlaştırır. Sekiz ReLU birimi ve tek doğrusal çıkış toplam 41 parametre içerir. Etiket, PID’nin sınırlama öncesi darbe isteğinden oturumun mantıksal nötrü çıkarılarak elde edilir. Oturum bazında ayrılan eğitim, doğrulama ve test kümelerinde sırasıyla 2.503, 644 ve 353 örnek vardır. ESP32 tahmini 1466 µs tabanına ekler, 1458–1482 µs aralığına sınırlar ve yuvarlar. Ardından 7 µs mekanik boşluk telafisi ve 1470 µs merkez tutma uygular.
- **Bulanık kontrol** hata ve hız için negatif, sıfır ve pozitif üyelikleri dokuz sabit Sugeno kuralıyla birleştirir. V2 giriş ölçeklerini ve kazancı PID verileriyle ayarladı. V3, hedef yakınında düşük hızlarda ilk denetleyiciye yumuşak geçiş yapar.

## Sonuçlar

Ayrı test oturumunda komut MAE değeri **0,05483 µs** oldu. Testteki 353 örneğin 352’sinde konum 130 mm’nin üzerindeydi. Bu sonuç ağırlıklı olarak sensörden uzak taraftaki davranışı yansıtıyor. Python ve ESP32, on girdinin tamamında aynı yuvarlanmış sanal darbeyi üretti. Bu kontrol mekanik telafi öncesindeki çıkarımı doğrular. [Karşılaştırma verileri](results/parity.csv)

24 Aralık 2026 Jetson pilotları, ortalama ± örnek standart sapması.

| Denetleyici | Koşu | Konum MAE (mm) | ±5 mm içinde süre (%) |
|---|---:|---:|---:|
| PID | 7 | 10.64 ± 1.44 | 37.95 ± 5.74 |
| MLP | 6 | 12.03 ± 2.65 | 36.42 ± 7.73 |
| İlk bulanık | 7 | 30.53 ± 18.51 | 17.38 ± 29.66 |

Pilotların başlangıç koşulları farklıydı. Bu verilerle yöntemler arasında üstünlük sıralaması yapılamaz.

27 Aralık 2026’da yerel MLP ile 100 ve 150 mm nominal başlangıçlarından onar koşu yapıldı. 20 koşuda 12.215 geçerli aktif örnek kaydedildi. İlk 20 s için koşu başına konum MAE ortalaması 9,19 ± 3,40 mm oldu. Başarı için her koşunun son 10 saniyesinde toplam en az 5 saniye bant içinde kalmak gerekiyordu. Özgün ±5 mm ölçütünde 3/20 koşu başarılıydı. Aynı kayıtlar ±10 mm bandında değerlendirildiğinde sonuç 16/20 oldu. Sonraki üç geliştirme pilotu değerlendirme dışındadır.

[Koşu sonuçları](results/field.csv) · [Özet](results/summary.csv). `10_to_20` sütunları 10–20 s arasındaki sabit pencereyi kullanır. Ana sonuç her koşunun kendi son 10 saniyesine dayanır.

## Katkılar

- **Eyüp Durmuş** — kontrol yazılımları, Jetson–ESP32 haberleşmesi, eğitim, gömülü uygulama, deneyler ve analiz.
- **Nevzat Caner Göksu** — mekanik tasarım, üretim ve düzeneğin kurulması.
- **Mustafa Erdinç** — donanım, elektronik ve elektromekanik bileşen seçimi ve fiziksel montaj.

## Lisanslar

Özgün kaynak kodlar [MIT](LICENSE) kapsamındadır. Dokümantasyon, fotoğraf, model parametreleri ve deney sonuçları [CC BY 4.0](LICENSE-CC-BY-4.0.txt) kapsamındadır. [Kapsam ve atıf](LICENSING.md)
