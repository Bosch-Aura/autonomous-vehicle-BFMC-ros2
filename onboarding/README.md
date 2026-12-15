# onboarding

Landing para alumnos que nunca trabajaron con vehículos autónomos. Tiene dos caminos:

- **Aprender vehículos autónomos**: recorrido guiado de 6 paradas (qué es, hardware, percepción, decisión, control y ROS2), con interacciones y preguntas de repaso.
- **Conocer el proyecto AURA**: mapa del repositorio y de los paquetes `bfmc_*`, con enlaces a la documentación.

Es HTML, CSS y JavaScript sin dependencias ni paso de build. El progreso se guarda en el navegador de cada persona.

## Archivos

| Archivo | Qué tiene |
|---|---|
| `index.html` | Todo el contenido: textos, paradas, glosario y referencias |
| `styles.css` | Diseño. Los colores con significado (percibir, decidir, actuar) son variables en `:root` |
| `app.js` | Navegación, progreso y las interacciones de cada parada |

## Cómo verla en tu máquina

Abrí `index.html` con el navegador, o levantá un servidor local:

```bash
cd onboarding
python3 -m http.server 8000
```

Y entrá a <http://localhost:8000>.

## Cómo se publica

El workflow [`.github/workflows/onboarding-pages.yml`](../.github/workflows/onboarding-pages.yml) publica esta carpeta en GitHub Pages cada vez que un cambio en `onboarding/` llega a `dev`. También se puede correr a mano desde la pestaña Actions.

Configuración inicial, una sola vez y con permisos de admin del repo:

1. En GitHub, ir a **Settings → Pages**.
2. En **Build and deployment → Source**, elegir **GitHub Actions**.
3. Correr el workflow **Onboarding Pages** (pestaña Actions → Run workflow) o mergear un cambio de `onboarding/` a `dev`.

La página queda en `https://bosch-aura.github.io/autonomous-vehicle-BFMC-ros2/`.

## Cómo agregar o corregir contenido

- **Texto de una parada**: editar el `<article class="stop">` correspondiente en `index.html`.
- **Un dato técnico nuevo**: agregarlo con su fuente. La fuente va en la lista de referencias (`<li id="ref-N">`) y se cita en el texto con `<a class="cite" href="#ref-N">[N]</a>`. No agregar datos sin fuente.
- **Una palabra al glosario**: agregar un `<div id="g-palabra">` en el glosario y marcarla en el texto con `<span class="term" tabindex="0" data-g="palabra">`. La definición aparece sola al pasar el mouse.
- **Datos de AURA**: la fuente es `docs/ARQUITECTURA.md`. Si cambia la arquitectura, actualizar también la parada correspondiente y la sección "Conocer AURA".
