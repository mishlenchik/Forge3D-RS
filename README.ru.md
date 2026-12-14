# Forge3D-RS · v0.8.0

[English](README.md) · [Инструкция для агента](.agents/skills/forge3d-rs/SKILL.md) · [CLI](crates/forge-cli/USAGE.md) · [Архитектура](PLAN.md)

Моделируйте, проверяйте и экспортируйте 3D-объекты из Rust, терминала или MCP-клиента. Начните со сценария сцены или GLB, измерьте зазоры до применения правок и проверьте результат на листе с несколькими ракурсами в AgX.

![Сатиновый металл и следы щетины на корпусе HELIO](docs/assets/helio_v2_satin_macro.png)

**HELIO.** Матовые мазки отличаются от сатинового металла не только цветом, но и шероховатостью.

## Собрать лампу

Нужны стабильный Rust и системный компоновщик. На Windows установите MSVC C++ Build Tools и Windows SDK. Команды выполняйте в корне проекта. После сборки добавьте `target/release` в PATH или вызывайте `./target/release/forge3d` напрямую.

```sh
cargo build --release
forge3d doctor
forge3d skill
forge3d export crates/forge-cli/examples/studio-lamp.yaml lamp.glb
forge3d render lamp.glb lamp.png 1280 960
```

Команда `forge3d preview --live lamp.glb` открывает интерактивное окно. Не закрывайте stdin. Для фонового теста IPC без окна запустите `forge3d preview --live-bench lamp.glb`.

## Winter City и декларативные сцены

В корне репозитория выполните `forge3d validate examples/winter_city_v08.yaml`, затем `forge3d render examples/winter_city_v08.yaml city.png 1600 1000 --beauty --camera street`. Без `--beauty` получится диагностический лист из четырёх панелей. Внутренние тестовые сцены перенесены в `forge3d bench --help`.

Для короткого примера откройте пустую папку с доступным через PATH бинарником. В [рецепте YAML](crates/forge-agent/src/mcp/example.yaml) есть поворот XYZ в градусах, фаски, небо, три вида света, именованная камера, процедурный снег и рисунок на стене. Последняя команда повторяет тот же сценарий через MCP: две картинки и GLB попадут в отдельную папку.

```sh
forge3d schema > recipe.schema.json
forge3d schema --format yaml-example > dusk.yaml
forge3d validate dusk.yaml
forge3d render dusk.yaml dusk.png 960 640 --beauty --camera street
forge3d render dusk.yaml sheet.png 1280 960 --diagnostic
forge3d export dusk.yaml dusk.glb
mkdir dusk-session
forge3d schema --format mcp-example | forge3d mcp dusk-session Dusk
```

Схема описывает последовательность команд, а не готовый меш. В MCP значение `op` становится именем инструмента, остальные поля передаются как аргументы. [Примеры YAML и MCP](.agents/skills/forge3d-rs/SKILL.md). Ссылки на детали, связи шейдеров и пути к файлам проверяются при выполнении. Глубокие пересечения остаются в `overlap_warnings`, а касания менее 5 мм попадают в `surface_contacts`. Стыки родителя и дочерней детали, а также явно прикреплённый декор не дают ложных предупреждений.

## От импорта GLB до анимации

![Импорт, исправление сетки, петли у суставов и движение Barramundi Fish](docs/assets/stage7_dirty_glb_gauntlet.png)

В [модель Microsoft](NOTICE) намеренно внесли дефекты, затем исправили сетку, построили петли в местах сгиба, привязали скелет и добавили вторичное движение. После ретопологии **1 942 из 2 316 граней** стали четырёхугольниками. Проверенный GLB хранит одну позу контакта. Анимация вынесена в отдельные ролики AV1 в MP4 и WebM: 48 кадров при 24 кадрах/с.

![Текстурированная модель в позе контакта, рендер на RTX 4060](docs/assets/Stage7-Gauntlet-RTX4060.png)

### Замеры на Windows

NVIDIA GeForce RTX 4060 Laptop GPU · драйвер 610.88 · Vulkan. В обоих прогонах использовалась одна сцена из 4 446 треугольников.

| Измерение | Первый прогон | После пересборки |
| --- | ---: | ---: |
| Кадр 1600 × 1200 без окна, полное время | 411,34 мс | 379,50 мс |
| От запроса MCP до применения, p50 | 0,175 мс | 0,179 мс |
| От запроса MCP до применения, p95 | 0,312 мс | 0,295 мс |
| Доставлено правок | 128/128 | 128/128 |

В каждом прогоне отрисован один кадр: видимость рассчитывал CPU, шейдер WGSL исполнял GPU. Для IPC измеряли последовательные смещения детали на 1 мм без загрузки, отрисовки и вывода на экран. Это не FPS и не задержка дисплея.

## Подключить агента

Создайте отдельную папку с правом записи и замените оба абсолютных пути на свои. Для пакетной работы используйте `forge3d mcp`.

**[Claude Desktop](https://modelcontextprotocol.io/docs/develop/connect-local-servers)** (`claude_desktop_config.json`) и **[Cursor](https://cursor.com/docs/mcp)** (`.cursor/mcp.json`) используют этот JSON. Если `mcpServers` уже существует, добавьте в него только запись `forge3d`.

```json
{
  "mcpServers": {
    "forge3d": {
      "command": "C:/Forge3D-RS/target/release/forge3d.exe",
      "args": ["mcp", "C:/ForgeScenes", "Studio"]
    }
  }
}
```

**[Codex CLI](https://developers.openai.com/codex/mcp/)** использует TOML, а не JSON. Выполните команду **или** добавьте секцию в `~/.codex/config.toml`.

```sh
codex mcp add forge3d -- "C:/Forge3D-RS/target/release/forge3d.exe" mcp "C:/ForgeScenes" Studio
```

```toml
[mcp_servers.forge3d]
command = "C:/Forge3D-RS/target/release/forge3d.exe"
args = ["mcp", "C:/ForgeScenes", "Studio"]
```

**[Другой stdio-клиент](https://modelcontextprotocol.io/specification/latest/basic/transports)**: перенесите поля запуска в конфигурацию клиента. Передавайте по одному сообщению JSON-RPC на строку. Оставьте stdout для MCP.

```json
{"command":"/opt/forge3d/bin/forge3d","args":["mcp","/srv/forge-scenes","Studio"]}
```

Пример запроса: «Импортируй lamp.glb, отдели измеренные данные от предположений о деталях и укажи минимальную толщину стенки среди замеров. Не меняй исходник».

[MIT OR Apache-2.0](LICENSE) · [Авторы и источники](NOTICE) · [Как помочь](CONTRIBUTING.md) · [Безопасность](SECURITY.md)
