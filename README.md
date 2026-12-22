# Kinora

C++ ile yazılmış bir video motoru. Tarayıcı, WebGL ya da ekran kartı istemez: sahneyi C++ ile yazarsın, program her kareyi kendisi çizer, sesi sentezler ve MP4 üretir.

| 3B | Motion design |
|---|---|
| ![Domino filminden bir kare](docs/domino.jpg) | ![Bir Kare filminden bir kare](docs/bir-kare.jpg) |

## Başlangıç

Gerekenler: C++20 derleyicisi (g++ 11+ ya da clang++ 14+), Python 3 ve MP4 için ffmpeg.

```bash
python3 tools/kinora.py doctor                       # makineyi kontrol eder
python3 tools/kinora.py new filmim.cpp --motion      # şablon: --3d, --motion ya da ikisi de yok
python3 tools/kinora.py filmim.cpp --sheet           # filmin özet kareleri, tek görselde
python3 tools/kinora.py filmim.cpp -o filmim.mp4 --draft   # yarı boy hızlı deneme
python3 tools/kinora.py filmim.cpp -o filmim.mp4     # son çıktı
```

CMake ile: `cmake -B build -DKINORA_FILM=$PWD/filmim.cpp && cmake --build build --config Release`, sonra `build/film -o filmim.mp4`.

ffmpeg yoksa film, motorun kendi yazıcısıyla sesli `.avi` olarak çıkar.

## Neler var

| Alan | İçerik |
|---|---|
| 3B | Fiziksel tabanlı malzemeler (metal, vernik, cam, ışıklı), yumuşak gölge, stüdyo ortam ışıkları, HDR ortam, zemin yansıması, alan derinliği, hareket bulanıklığı, bloom, sis, parçacıklar, 3B yazı, OBJ modeller, C++ ile yazılan piksel shader'ları |
| Motion design | Keyframe'li katmanlar, parent/null, alpha ve luma matte, şekil dönüşümü, çizilen çizgi, repeater, 2.5B kamera, sıvı birleşme, özel bezier eğrileri, wiggle, squash, odometre, maskeli yazı, konfeti |
| 2B | Vektör çizim, SVG yolları, degrade, gölge, parıltı, bulanık cam, görseller, metin (Türkçe dahil), harf harf animasyon |
| Ses | Sentezlenen müzik, davul, efektler, WAV/MP3 yükleme, seslendirme altında otomatik kısılan müzik, master |
| Film | Sahneler, 11 geçiş, altyazı (gömülü ve `.srt`), MP4, WebM, MOV (alfa kanallı), GIF, AVI, PNG, yalnız değişen sahneyi yenileme |

Tüm komutlar: `python3 tools/kinora.py filmim.cpp --help`. API, `include/kinora/` altındaki başlıklarda açıklamalıdır; `kinora.h` hepsini içerir.

## Örnekler

- `examples/domino.cpp`: 3B film. Altın bir top ışıkları açar, domino dizisini devirir.
- `examples/bir_kare.cpp`: motion design filmi. Bir kare, 24 kare, bir saniye.

## Bir filmi değiştirmek

Her sahne ayrı bir dosya olarak saklanır (`.kinora/` klasörü). Bir sahneyi değiştirdikten sonra yalnız onu yenile:

```bash
python3 tools/kinora.py filmim.cpp -o filmim.mp4 --redo sahne_adi
```

## Yapı

```
include/kinora/   herkese açık API
src/            motor
templates/      new komutunun şablonları
examples/       örnek filmler
assets/fonts/   Sora, JetBrains Mono ve yedek olarak Inter (SIL Open Font License)
skill/          Claude skill talimatları; paket, bu dosya ile motorun `engine/` adlı kopyasıdır
third_party/    stb_truetype, stb_image, stb_image_write (public domain / MIT)
```
