# Крок 4. Зібрати

Виконуйте команди **в терміналі VS Code**, у вікні, де відкрито Dev container:

1. У лівому нижньому куті має бути `Dev Container: KPI Rover`.
2. Відкрийте термінал: меню *Terminal → New Terminal*.
3. Рядок має починатися з `[docker:pc]`.

Перша команда завантажить код драйверів лідара, друга збере всі програми робота. Це триватиме кілька хвилин.

```bash
./rover.sh deps
./rover.sh pc colcon build --symlink-install
```

**Має вийти:** наприкінці рядок `Summary: 8 packages finished`. Слова `stderr output` під ним і `DeprecationWarning` у
першій команді — це попередження, не помилки.
