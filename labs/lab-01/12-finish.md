# Завершити

Усі команди виконуйте в терміналі VS Code, у вікні з Dev container.

Дайте відповіді в [журналі](journal.md) своїми словами, без ШІ:

1. Чим небезпечна швидкість 0,5, якщо робот усе одно доїхав?
2. Яка зміна допомогла найбільше і чому?
3. Чим ви заплатили за швидкість і як це вплине на пошук кубиків камерою?

Потім покажіть відповіді агентові й попросіть знайти прогалини. Збережіть роботу:

```bash
git add -A
git commit -m "Lab 01: simulation speed"
git push -u origin lab-01
```

На GitHub відкрийте pull request. За замовчуванням GitHub пропонує надіслати його в репозиторій KPI-Rover, тому змініть:

- **base repository:** ваш fork, `<login>/ros_sw`;
- **base:** `course`.

Злийте pull request, потім поставте тег:

```bash
git switch course
git pull
git tag lab-01-done
git push origin lab-01-done
```
