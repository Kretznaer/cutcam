# CutCAM

*Software CAM y de control para corte y grabado láser (GRBL).*

Programa para cortar, marcar y grabar imágenes con láseres que usan controlador **GRBL**, como la mayoría de los láseres de diodo. Se configura para cualquier tamaño de cama y potencia máxima, y permite guardar varias máquinas.

> **Estado de las pruebas:** por ahora CutCAM se está probando con una **Creality Falcon 5W**. En próximas versiones se probará con otras marcas y modelos de láser GRBL.

![CutCAM en modo oscuro](docs/img/principal.png)

## Capturas

**Varias hojas y varias camas por hoja.** Cada hoja es una pestaña y dentro puedes tener varias camas a la vista, ordenadas en filas de hasta 5. Marca con la casilla **Cortada** las que ya terminaste: la pestaña lleva la cuenta (por ejemplo «3/6 ✓»).

![Marcar camas como cortadas y cambiar de hoja](docs/img/camas.gif)

![Una hoja con seis camas, tres ya cortadas](docs/img/hojas_y_camas.png)

**Vista previa** con el recorrido del láser, el tiempo estimado y la longitud de corte.

![Vista previa del trabajo](docs/img/vista_previa.png)

**Menú del clic derecho**: cortar, copiar, pegar, duplicar, agrupar y bloquear (los objetos bloqueados muestran un candado).

![Menú del clic derecho con objetos bloqueados](docs/img/menu_contextual.png)

## Instalación

CutCAM funciona en **Linux** y **Windows**. Necesita Python 3.8 o superior y Git.

### Linux

1. Instala Git si no lo tienes (en Ubuntu, Linux Mint o Pop!_OS: `sudo apt install git`).
2. Descarga e instala CutCAM:

   ```bash
   git clone https://github.com/Kretznaer/cutcam.git
   cd cutcam
   bash instalar.sh
   ```

   El instalador:
   - instala los paquetes del sistema que hacen falta;
   - crea un entorno de Python propio en la carpeta `.venv`;
   - agrega **CutCAM** al menú de aplicaciones;
   - da permiso a tu usuario para usar el puerto USB (grupo `dialout`);
   - quita de las librerías las partes que CutCAM no usa, para que ocupe menos.
3. **Cierra sesión y vuelve a entrar** (o reinicia) para que el permiso del puerto USB tenga efecto.
4. Abre CutCAM desde el menú de aplicaciones. El láser aparecerá como `/dev/ttyUSB0` o `/dev/ttyACM0`.

**Actualizar en Linux:** en el programa, **Herramientas → Buscar actualizaciones**, o en la terminal, dentro de la carpeta `cutcam`:

```bash
bash actualizar.sh
```

### Windows (10 y 11)

1. Instala **Python** desde [python.org](https://www.python.org/downloads/). Durante la instalación marca la casilla **«Add python.exe to PATH»**.
2. Instala **Git para Windows** desde [git-scm.com](https://git-scm.com/download/win).
3. Abre **Símbolo del sistema** o **PowerShell** y descarga CutCAM:

   ```bat
   git clone https://github.com/Kretznaer/cutcam.git
   cd cutcam
   .\instalar.bat
   ```

   En PowerShell hay que escribir `.\` delante del nombre; sin eso responde «no se reconoce como nombre de un cmdlet».

   También puedes abrir la carpeta `cutcam` en el Explorador y hacer **doble clic en `instalar.bat`**.

   El instalador crea un entorno de Python propio en la carpeta `.venv`, quita de las librerías las partes que CutCAM no usa y pone un acceso directo de **CutCAM** en el escritorio y en el menú Inicio.
4. Abre CutCAM desde el acceso directo. El láser aparecerá como un puerto **COM** (COM3, COM4…). Si no aparece ninguno, instala el driver **CH340**.

**Actualizar en Windows:** en el programa, **Herramientas → Buscar actualizaciones**, o doble clic en **`actualizar.bat`** (desde la terminal: `.\actualizar.bat`).

> Las actualizaciones automáticas solo funcionan si descargaste CutCAM con `git clone`. Si bajaste el ZIP desde GitHub, tendrás que descargarlo de nuevo para cada versión.

### Instalación manual (Linux o Windows)

Si prefieres no usar los instaladores:

```bash
pip install -r requirements.txt
python cutcam.py
```

En Linux usa `python3` en lugar de `python`.

Los archivos de prueba están en `ejemplos/`.

## Uso rápido

1. **Abrir** un SVG, DXF, PDF, Illustrator `.ai` o una imagen PNG/JPG/BMP (o arrastrarlo a la ventana). Cada color se convierte en una capa.
2. Coloca el diseño en la cama arrastrándolo o escribiendo X, Y y Ancho. *Rotar 90°*, *Duplicar* y *Centrar* están en la barra.
3. En la tabla de capas define velocidad, potencia y pasadas. El orden de la tabla es el orden de ejecución: deja el corte al final.
4. En la pestaña **Láser**:
   - Conecta.
   - Mueve el cabezal con las flechas hasta la esquina inferior izquierda donde quieres la pieza.
   - Deja "Iniciar desde: Posición actual".
   - **Encuadrar** recorre el contorno con el láser apagado.
   - **Iniciar** arranca el trabajo.
5. **DETENER** frena el movimiento y apaga el láser al instante.

## Guardar el trabajo (proyecto .cutcam)

Para repetir un corte más adelante:
- **Archivo → Guardar proyecto (Ctrl+S)** guarda todo en un solo archivo `.cutcam`: todas las camas con sus nombres, los diseños e imágenes (con su posición, escala y ajustes de grabado), el orden de las capas con *Mostrar* y *Salida*, y los parámetros y nombres de las capas usadas.
- **Guardar como… (Ctrl+Shift+S)** guarda una copia con otro nombre.
- Se abre con **Abrir… (Ctrl+O)** o arrastrándolo a la ventana.
  - Si la máquina del proyecto existe, se activa sola.
  - Si desde entonces recalibraste alguna capa, te pregunta si usar los parámetros guardados en el proyecto (repetir el corte tal cual) o los actuales de la máquina.
- Los proyectos `.laserpy` guardados con versiones anteriores se siguen abriendo. Al guardarlos se proponen como `.cutcam`.
- El título de la ventana muestra un **•** cuando hay cambios sin guardar. Al cerrar o abrir otro proyecto, CutCAM te ofrece guardarlos.

## Hojas y camas (como las placas de un slicer)

**Hojas:** las pestañas sobre el lienzo son hojas de trabajo (Hoja 1, Hoja 2…). Se crean con **＋ Nueva hoja** o **Ctrl+T**. Doble clic en la pestaña para renombrarla.

**Camas:** cada hoja puede tener **varias camas a la vista**, ordenadas en una matriz de hasta 5 columnas (la 6.ª aparece debajo de la 1.ª, y así sucesivamente). Sirve para gestionar varios cortes a la vez y ver cuáles están listos. Para agregar una, usa **＋ Agregar cama a esta hoja** o el clic derecho en una zona vacía.

- Cada cama lleva su **número en la esquina inferior derecha** y la casilla **☐ Cortada** en la esquina superior derecha. La máquina de la cama activa se ve en el selector de arriba. Al alejar mucho el zoom, la casilla se reduce a un cuadrito dentro de la esquina (o se oculta si la cama es diminuta) para no tapar nada; el velo verde sigue indicando cuáles están cortadas.
  - Al marcarla, la cama se pinta de verde.
  - La pestaña resume el avance, por ejemplo «Hoja 1 · 2/3 ✓».
- **Cama activa** (borde azul): se elige con un clic en ella, o seleccionando uno de sus objetos.
  - Las reglas, las coordenadas X/Y y la máquina mostrada son las de la cama activa.
  - Lo que se importa va a la cama activa.
  - *Enviar al láser*, *Encuadrar*, *Vista previa* y *Exportar G-code (Ctrl+E)* trabajan sobre la cama activa, en sus propias coordenadas.
- **Cada cama tiene su máquina:** se elige en **Máquina de «Cama N»**. Una cama u hoja nueva empieza con la máquina de la cama activa.
- **Arrastrar un objeto** de una cama a otra lo cambia de cama.
- **Clic derecho en una zona vacía de una cama:** activar, marcar como cortada o pendiente, renombrar, pegar aquí, agregar o eliminar la cama.
- **Archivo → Exportar todas las camas (Ctrl+Shift+E):**
  - Crea un archivo por cama de todas las hojas, cada uno con su máquina.
  - Si hay camas marcadas como cortadas, pregunta si exportar **solo las pendientes** o todas.
- El proyecto `.cutcam` guarda las hojas, sus camas, la máquina de cada una y cuáles están cortadas. Marcar una cama como cortada también se puede deshacer.

### Máquinas

Con **⚙** (junto al selector de máquina, o Herramientas → Máquinas) puedes agregar, editar, duplicar o eliminar máquinas.
- Cada máquina tiene **su nombre propio**. Así puedes distinguir equipos del mismo modelo, por ejemplo «Falcon taller» y «Falcon casa».
- También tiene su **tamaño de cama**, su **potencia máxima** (S de `$30`), su velocidad de viaje y sus baudios.
- **Cada máquina guarda sus propios parámetros de capas.** El rojo puede cortar a 400 mm/min en una y a 1200 en otra.
- El proyecto `.cutcam` guarda la máquina de cada cama y los parámetros de cada máquina.

## Dibujar en el área de trabajo

**Herramientas** (barra de la izquierda):

| Atajo | Herramienta | Shift |
|---|---|---|
| `V` | Seleccionar | — |
| `L` | Línea | ángulos de 45° |
| `P` | Polilínea | — |
| `R` | Rectángulo | cuadrado |
| `E` | Elipse | círculo |
| `G` | Polígono (al elegirlo aparece **Lados** justo debajo) | — |
| `T` | Texto (cualquier fuente instalada, altura en mm) | — |

**Polilínea:** clic en cada punto. Termina con doble clic, Enter o clic derecho. Haz clic en el primer punto para cerrarla.

**Esc:** cancela lo que estás dibujando.

**Paleta de colores** (barra inferior):
- Elige el color con el que se dibuja.
- Si hay objetos seleccionados, los pasa a ese color, es decir, a esa capa.

## Vista previa (Ctrl+P)

Abre una ventana aparte con el trabajo tal como lo recorrerá el láser:
- Puedes activar o desactivar la vista de los **trazos de corte**, la **ruta del láser** (desplazamientos con el láser apagado, en rojo discontinuo) y las imágenes.
- Muestra el **tiempo estimado**, la **longitud total de corte**, los desplazamientos y el tamaño del trabajo.
- Incluye un detalle por capa, en orden de ejecución.
- **Paso a paso:** con la barra o el botón *Reproducir* ves en qué orden se corta cada trazo, con la posición del cabezal.

## Cortar trazos (✂, tecla C)

Funciona como las tijeras de Illustrator:
- **Clic sobre un trazo abierto:** lo corta en ese punto y quedan dos trazos.
- **Trazo cerrado:** clic en un punto (queda marcado en rojo) y clic en un segundo punto del mismo trazo; se separa en dos.
- **Arrastrar una línea (cuchilla):** corta todos los trazos que cruza.

Cada tramo queda como un objeto propio, así que puedes asignarle otra capa, borrarlo o moverlo.

## Trazos fuera de la cama

Lo que queda totalmente fuera de la cama nunca se envía al láser. Para lo que sale **en parte**, en la pestaña **Láser → Fuera de la cama** eliges:

- **Recortar** (por defecto): se corta o graba solo la parte que está dentro de la cama; lo de afuera se ignora. En las imágenes se graba solo la zona que cae dentro.
- **Omitir el trazo completo:** el trazo o la imagen que sale de la cama no se hace en absoluto.

La vista previa, el aviso antes de iniciar y la exportación de G-code indican cuántos trazos estaban fuera y qué se hizo con ellos.

## Menú del clic derecho

Con clic derecho sobre un trazo, imagen o selección se abre un menú con:
- **Cortar (Ctrl+X), Copiar (Ctrl+C) y Pegar aquí (Ctrl+V).**
  - *Pegar aquí* coloca la esquina inferior izquierda donde hiciste clic.
  - Con Ctrl+V se pega desplazado 5 mm cada vez.
  - Se puede copiar en una cama y pegar en otra.
- **Duplicar (Ctrl+D)** y **Eliminar (Supr)**.
- **Agrupar (Ctrl+G)** y **Desagrupar (Ctrl+Shift+G)**.
- **Bloquear (Ctrl+L)** y **Desbloquear (Ctrl+Shift+L).**
  - Un objeto bloqueado **no se puede mover, borrar, escalar, rotar, reflejar, cortar con las tijeras ni cambiar de capa**.
  - Sí se puede seleccionar, copiar y enviar al láser.
  - Al seleccionarlo se ve un **candado** pequeño en blanco y negro en su esquina superior derecha.
  - El bloqueo se guarda en el proyecto. Las copias que pegues salen desbloqueadas.

Todo esto también está en el menú **Editar**.

## Alinear y transformar

Debajo de la barra principal está la paleta **Alinear y transformar**:
- **Alinear:** izquierda, centro horizontal, derecha, arriba, centro vertical y abajo.
  - Con *Alinear a: Selección*, los objetos se alinean a los bordes del conjunto seleccionado.
  - Con *Cama*, se alinean a la cama. Con un solo objeto siempre se alinea a la cama, por ejemplo para centrarlo.
- **Distribuir:** reparte 3 o más objetos con la misma separación, en horizontal o en vertical.
- **Rotar:**
  - Escribe el ángulo en el recuadro **Rotar** (por defecto 90°). Enter gira la selección ese ángulo en sentido antihorario.
  - Los botones giran el ángulo del recuadro: antihorario (**Ctrl+R**) y horario (**Ctrl+Shift+R**). También hay un botón de 180°. El botón **Rotar** del panel usa el mismo ángulo y lo muestra en su nombre.
  - **Con el ratón:** al seleccionar algo aparece un círculo sobre el centro de la parte de arriba. Arrástralo para girar: se ve el contorno girado y el ángulo junto al cursor. Con **Shift** gira de 15 en 15°.
  - La selección gira alrededor de su centro.
- **Patrón (repetir):** botón de cuadrícula al final de la paleta, **Ctrl+Shift+D**, menú *Editar* o clic derecho. Repite la selección:
  - **Rectangular:** columnas × filas, con la separación medida entre objetos o entre centros, y la dirección (derecha/izquierda, abajo/arriba).
  - **Circular:** número total de copias, ángulo total (360° = todo el círculo), radio y sentido; opcionalmente cada copia gira hacia el centro.
  - Mientras ajustas los valores ves una vista previa naranja en el lienzo, el tamaño total y un aviso si algo queda fuera de la cama. Las copias son objetos independientes y se deshacen de una vez con Ctrl+Z.
- **Simetría (espejo):** horizontal, de izquierda a derecha (**Ctrl+H**), y vertical, de arriba a abajo (**Ctrl+J**).

Todo funciona con trazos, grupos, varios objetos e imágenes, y cada acción se puede deshacer con Ctrl+Z.

## Escalar

En el panel *Objeto seleccionado*:
- **Mantener proporción activado:** al cambiar el ancho o el alto, el otro se ajusta solo.
- **Mantener proporción desactivado:** el ancho y el alto se cambian por separado (deformar).
- **Escala X / Escala Y:** porcentajes separados para cada eje. Escribes el valor y pulsas **Enter** para aplicarlo. Con *Mantener proporción* activado, la Y sigue a la X.
- **Con el ratón:** la selección muestra 8 tiradores.
  - Las **esquinas** escalan ancho y alto.
  - Los **laterales** escalan un solo eje.
  - El lado o la esquina opuesta queda fijo.
  - Si *Mantener proporción* está activado, las esquinas conservan la proporción. Mantén **Shift** para invertir ese comportamiento mientras arrastras.
  - Abajo se ve el tamaño en mm mientras arrastras.
  - Funciona con trazos, grupos, selecciones múltiples e imágenes.
- Todo funciona también con varios objetos seleccionados a la vez: se escalan, mueven y rotan como un conjunto.

Funciona igual con vectores e imágenes.

## Calibración

**Ejes (pasos/mm):**
1. Marca una línea de 100 mm (o solo mueve el cabezal).
2. Mide lo que realmente recorrió.
3. Escribe la medida. El programa calcula el nuevo `$100` / `$101` y lo guarda en la máquina.

**Test de material:**
- Graba una cuadrícula potencia × velocidad con etiquetas, en relleno o en contorno.
- Se graba desde la posición actual del cabezal.
- También puedes encuadrarla o exportarla.
- Sirve para encontrar los parámetros de cada material.

## Modo oscuro

Menú **Ver → Modo oscuro**. Se recuerda para la próxima vez.

## Grabado de imágenes

Al seleccionar una imagen aparece el panel **Grabado de imagen**. En el lienzo la imagen se ve tal como quedará grabada.

**Modos:**
- **Floyd-Steinberg:** el mejor para fotos.
- **Bayer:** trama regular.
- **Escala de grises:** varía la potencia entre el mínimo y el máximo.
- **Umbral:** solo blanco y negro, ideal para logos.

**Ajustes:**
- **Intervalo:** distancia entre líneas. En láseres de diodo de 5 W, 0.1 mm (≈254 DPI) es un buen punto de partida.
- **Brillo, contraste e invertir:** para preparar la imagen sin salir del programa.
- **Bidireccional:** graba en ida y vuelta, así tarda la mitad.
- **Overscan:** distancia que el cabezal sigue de largo a cada lado de la línea para acelerar y frenar sin quemar más los bordes.

**Antes de grabar:**
- Las imágenes se graban antes que las capas vectoriales.
- Deja libres unos milímetros a la izquierda y a la derecha (el overscan).
- Valores de partida en madera: 3000 mm/min al 40–60 %. Ajústalos con una prueba.

## Trabajar desde la tarjeta SD/TF (sin cable)

**Exportar G-code** guarda el archivo listo para trabajar desde la tarjeta (probado con la Creality Falcon):
- Usa **coordenadas absolutas**: el trabajo queda en la cama en la misma posición que en pantalla. Es lo que exige Creality para trabajar desde la tarjeta.
- Escribe al inicio la línea `; Bounds: X… Y… to X… Y…`, en el mismo formato que LightBurn. Con ella la Falcon hace el **encuadre con el primer pulso** del botón y **corta con el segundo**.
- Los comentarios van siempre en su propia línea, como los escribe LightBurn.

Pasos:
1. Copia el `.gcode` a la raíz de la tarjeta. La máquina lee el más reciente, así que es mejor dejar solo uno.
2. Enciende la máquina con el cabezal en el origen (esquina inferior izquierda).
3. Primer pulso: encuadre. Segundo pulso: corte.

## Notas

- **DXF desde AutoCAD:**
  - Se leen líneas, polilíneas (con arcos), círculos, arcos, elipses, splines y bloques.
  - Las unidades se toman de `$INSUNITS`.
  - Los textos no se importan: explótalos o conviértelos en polilíneas.
  - Las capas apagadas o congeladas se ignoran.
- **PDF e Illustrator (.ai):**
  - Se importan los trazos vectoriales con su color de contorno, o de relleno si no tienen contorno.
  - Los fondos blancos se ignoran.
  - Si el PDF tiene varias páginas, el programa pregunta cuál importar.
  - Convierte los textos a contornos (*Texto → Crear contornos*). Las imágenes incrustadas no se importan.
  - Los `.ai` deben guardarse con **"Crear archivo compatible con PDF"** activado (viene activado por defecto). Si un `.ai` antiguo no abre, expórtalo a PDF o SVG.
- **SVG desde Inkscape:** convierte los textos a trayectos (*Trayecto → Objeto a trayecto*).
- El tiempo estimado es aproximado, porque no cuenta aceleraciones.
- Prueba velocidad y potencia en un retazo antes de cortar la pieza real.
- Usa siempre gafas para láser de 450 nm y ventilación, y no dejes la máquina sola mientras trabaja.

## Actualizaciones futuras

- Relleno de áreas vectoriales
- Biblioteca de materiales
