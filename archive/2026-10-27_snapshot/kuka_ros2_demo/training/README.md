# Дообучение YOLO: ножницы (scissors) и ручка (pen)

## Состояние текущей модели `data/best_v2.pt`

| | значение |
|---|---|
| архитектура | YOLO11n-seg (nano, самая маленькая) |
| классы | black_screw, clamp, golden_screw, hinge, marker, washer |
| box mAP50 / mAP50-95 | 0.88 / 0.68 |
| mask mAP50 / mAP50-95 | 0.74 / 0.50 |
| обучение | остановлено на эпохе 45 из 200, лучшая эпоха = последняя (не досчитана) |
| аугментация | `degrees=0`, `flipud=0`: модель не видела повёрнутых деталей |
| val seg_loss | 1.89 при train 0.74: переобучение / мало данных |

Проверка: на скриншотах терминала модель находит `hinge` 0.90 и `washer` 0.86.
В датасете не было **фоновых изображений**, поэтому модель «видит» детали в любом
блике. Отсюда и ошибки на столе.

## Быстрый путь: ручка + ножницы (без старого датасета)

Сейчас детекция гибридная:
- `best_v2.pt` распознаёт black_screw, golden_screw, hinge, washer;
- `yoloe_scissors.pt` распознаёт **ножницы** без обучения (YOLOE zero-shot);
- **ручку** zero-shot не распознаёт (проверено), её нужно обучить.

Обучается отдельная маленькая модель только на `scissors` и `pen`. Старые классы не трогаем,
поэтому старый датасет не нужен. Разметка автоматическая: всё, что отличается от пустой плиты.

```bash
# vision-ноды остановлены, робот в park
cd ~/kuka_ws/src/kuka_ros2_demo/training
~/yolo-env/bin/python capture_autolabel.py --label pen      --count 60 --interval 3
~/yolo-env/bin/python capture_autolabel.py --label scissors --count 60 --interval 3
~/yolo-env/bin/python capture_autolabel.py --label none     --count 25 --interval 3   # винты/шайба/петля
# проверить ~/kuka_dataset/new/preview/ и удалить кривые кадры
~/yolo-env/bin/python train.py --datasets ~/kuka_dataset/new --model yolo11s-seg.pt \
    --name scissors_pen --install-as scissors_pen.pt
cd ~/kuka_ws && colcon build --packages-select kuka_ros2_demo
```
`vision_detect_node` сам подхватит `scissors_pen.pt` вместо `yoloe_scissors.pt`.
Обучение на GTX 1070 занимает ~10–15 минут (torch cu126 уже установлен).

## Полное переобучение (все классы в одной модели)

### 0. PyTorch для GTX 1070
Уже сделано 2026-10-27: в `~/yolo-env` стоит torch 2.14.1+cu126, GPU видна.

### 1. Исходный датасет v2
Без него модель **забудет** старые классы. Он лежал у Emil:
`/home/emil/kuka_ros2/src/kuka_ros2_demo/data/YOLOV11/` (data.yaml + images/labels).
Скопировать в `~/kuka_dataset/original_v2/`.

### 2. Съёмка (той же камерой, в park-позе)
Остановить `vision_node` / `detect_node` (камера одна), поставить робота в park, затем:
```bash
~/yolo-env/bin/python capture.py --camera 2 --out ~/kuka_dataset/raw
```
Сколько нужно:
- **ножницы**: 150–250 кадров, **ручка**: 150–250 кадров;
- разные повороты (весь круг 360°), ножницы открытые и закрытые, ручка с колпачком и без;
- на тех же кадрах старые детали (screw, washer, clamp…), чтобы модель различала pen и golden_screw;
- разный свет, блики на плите, частично перекрытые детали;
- **10–15% кадров пустые** (только плита и маркеры): это лечит ложные срабатывания.

Ещё вариант: запустить `detect_node` с `-p save_dir:=~/kuka_dataset/live`.
Он сохраняет каждый кадр, на котором робот искал деталь, и кадры с ошибками
тоже идут в датасет.

### 3. Черновая разметка
```bash
~/yolo-env/bin/python autolabel.py --images ~/kuka_dataset/raw --out ~/kuka_dataset/draft
```
Старые классы размечает `best_v2.pt`, новые размечает YOLOE по текстовому запросу.
**Обязательно проверить и исправить** в CVAT / Label Studio / Roboflow
(импорт «YOLO segmentation»). Превью разметки лежат в `draft/preview/`.

### 4. Обучение
```bash
~/yolo-env/bin/python train.py --datasets ~/kuka_dataset/original_v2 ~/kuka_dataset/draft --name hardware_v3
```
На GTX 1070 это примерно 1–2 часа. В конце печатается mAP по каждому классу.
Цель: mask mAP50-95 > 0.6 для каждого класса.

### 5. Подключение новой модели
1. `cp ~/kuka_dataset/runs/hardware_v3/weights/best.pt ~/kuka_ws/src/kuka_ros2_demo/data/best_v3.pt`
2. В `vision_detect_node.py` поменять `best_v2.pt` на `best_v3.pt` (или передать `-p weights_path:=...`).
3. В `hardware_database.py` → `SCREW_DATABASE` добавить (размеры **измерить**):
   ```python
   "scissors": {"length_mm": 130.0, "diameter_mm": 60.0, "threads": 0, "is_silver": True},
   "pen":      {"length_mm": 140.0, "diameter_mm": 10.0, "threads": 0, "is_silver": False},
   ```
   После этого голосовая нода сама начнёт понимать «scissors» и «pen».
4. В `pick_place_constants.get_pick_z_for_object` задать высоту захвата для обоих.
5. `colcon build --packages-select kuka_ros2_demo`

### Про захват вакуумом
- **Ножницы**: центр маски часто попадает в пустоту между кольцами. `vision_detect_node`
  теперь в этом случае берёт самую «глубокую» точку внутри маски (обычно лезвие или шарнир).
- **Ручка**: круглая, ~10 мм. Обычная присоска на цилиндре плохо держит. Нужна
  маленькая/гофрированная присоска, иначе захват будет срываться при любой точности
  распознавания.
