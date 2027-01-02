# Крок 9. Вибрати, що змінити

Ось що можна налаштувати:

| Що | Файл у `src/platform/` | Параметр |
|---|---|---|
| Як часто рахується фізика | `kpi_rover_worlds/worlds/room/room.world` | `max_step_size` |
| Чим малюються камера й лідар | той самий файл | `render_engine` |
| Розмір і частота кадрів камери | `kpi_rover_description/urdf/camera.xacro` | `width`, `height`, `update_rate` |
| Кількість точок і частота лідара | `kpi_rover_description/urdf/lidar.xacro` | `samples`, `update_rate` |
| Скільки навігація чекає на відповідь | `kpi_rover_bringup/config/navigation.yaml` | `default_server_timeout` |

Надішліть агентові такий запит:

> Ми виконуємо лабораторну 1, крок 9 (`labs/lab-01/09-choose-change.md`). Мої виміри: … Поясни, за що відповідає кожен параметр
> з таблиці, які значення можна спробувати й чим за це доведеться заплатити. Файли поки не змінюй.

Виберіть, з чого почати, і запишіть у [журнал](journal.md), чому та якої швидкості чекаєте.
