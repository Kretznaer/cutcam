# CutCAM

*Software CAM y de control para corte y grabado láser (GRBL).*

Programa propio para cortar, marcar y grabar imágenes con láseres GRBL, pensado para la **Creality Falcon 5W**.

## Instalación

Requiere Python 3.8 o superior.

```bash
pip install -r requirements.txt
python3 cutcam.py
```

**Linux:** para poder usar el puerto USB, agrega tu usuario al grupo `dialout` y cierra e inicia sesión:

```bash
sudo usermod -aG dialout $USER
```

El láser aparecerá como `/dev/ttyUSB0` o `/dev/ttyACM0`.

**Windows:** si no aparece ningún puerto COM, instala el driver CH340.

## Instalar desde Git y actualizar

```bash
git clone https://github.com/Kretznaer/cutcam.git
cd cutcam
bash instalar.sh
```

Para recibir los cambios nuevos tienes dos opciones:
- En el programa, entra a **Herramientas → Buscar actualizaciones**. Revisa si hay cambios, te los muestra y los instala; luego reinicias CutCAM.
- En la terminal, ejecuta `bash actualizar.sh`.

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

## Deshacer y rehacer

**Ctrl+Z** deshace y **Ctrl+Y** (o Ctrl+Shift+Z) rehace. También están en la barra superior y en el menú Editar.

Cubre todo lo que cambia el diseño: importar, dibujar, mover, escalar, rotar, cortar, agrupar, borrar, cambiar colores y cambiar los parámetros de capas e imágenes. Guarda hasta 100 pasos.

## Reglas

El lienzo tiene una regla horizontal (X) arriba y una vertical (Y) a la izquierda, en milímetros:
- El **0,0 es la esquina inferior izquierda** de la cama, y la Y crece hacia arriba.
- Siguen el zoom y el desplazamiento.
- Una marca roja indica la posición del cursor.

## Varias camas para la misma máquina (como las placas de un slicer)

Encima del lienzo hay **pestañas de camas**: Cama 1, Cama 2… Pulsa **＋ Nueva cama** o **Ctrl+T** para agregar una.
- Cada cama guarda **su propio diseño** y su propio historial de deshacer.
- Todas usan **la misma máquina y los mismos parámetros de capas**. Si cambias la velocidad del rojo en una cama, cambia en todas.
- *Mostrar*, *Salida* y el orden de las capas sí son propios de cada cama.
- La pestaña indica cuántos objetos tiene. Doble clic para renombrarla (por ejemplo, "Llaveros"). Arrástrala para cambiar el orden. La ✕ la cierra.
- **Exportar G-code (Ctrl+E):** exporta la cama activa con su nombre.
- **Archivo → Exportar todas las camas (Ctrl+Shift+E):** genera un archivo por cama en la carpeta que elijas, numerados en orden: `01_…_Cama_1.gcode`, `02_…_Llaveros.gcode`…
- Flujo típico: preparas todas las camas, cortas la primera, y cuando termina copias o envías la siguiente, sin volver a cargar ni a configurar nada.

## Varias máquinas

Como el selector de impresoras de un slicer, arriba del panel derecho está **Máquina:**, con la máquina activa:
- La máquina activa define el **tamaño de la cama**, la **potencia máxima** (S de `$30`), la velocidad de viaje y los baudios.
- **Cada máquina guarda sus propios parámetros de capas.** El rojo puede cortar a 400 mm/min en la Falcon y a 1200 en otra máquina.
- **Exportar G-code** genera el archivo para la máquina activa y sugiere su nombre.
- Con **⚙** (o Herramientas → Máquinas) puedes agregar, editar, duplicar (con sus perfiles) o eliminar máquinas.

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

**Imán 1 mm:** ajusta los puntos a la cuadrícula.

**Esc:** cancela lo que estás dibujando.

**Paleta de colores** (barra inferior):
- Elige el color con el que se dibuja.
- Si hay objetos seleccionados, los pasa a ese color, es decir, a esa capa.

## Seleccionar trazos y capas

**Selección:**
- Cada trazo del archivo importado (cada elemento del SVG, entidad del DXF o trazo del PDF/AI) es un objeto propio.
- Un clic sobre la línea selecciona solo ese trazo. Hacer clic en el interior vacío de una figura no selecciona nada.
- Arrastra un rectángulo para seleccionar varios, o usa Ctrl+clic.
- **Ctrl+A** selecciona todo.

**Agrupar (Ctrl+G) y Desagrupar (Ctrl+Shift+G):**
- Agrupar une los objetos seleccionados en uno solo.
- Desagrupar separa un nivel: un grupo pasa a sus objetos, y un objeto con varios contornos (por ejemplo, un texto) pasa a contornos sueltos.
- Los archivos con más de 4000 objetos se importan agrupados.

**Paleta de capas** (abajo, como en LightBurn). Los 20 cuadros están numerados del 00 al 19:
- Clic en un color: asigna esa capa a los trazos seleccionados. También es el color con el que se dibuja.
- El número está subrayado en las capas que se usan en la cama actual. Un punto (•) indica que la capa tiene nombre.
- **Nombre de la capa:** con clic derecho → *Cambiar nombre…*, o en el diálogo de parámetros, puedes ponerle un nombre como "MDF 3 mm corte" o "Acrílico grabado" para recordar para qué la calibraste.
  - El nombre aparece en la tabla de capas ("02 · MDF 3 mm corte") y al pasar el ratón sobre el cuadro, junto con su velocidad, potencia y pasadas.
  - Se guarda con los parámetros, así que sigue ahí al cerrar y volver a abrir el programa. Es propio de cada máquina.
- Doble clic o clic derecho: parámetros de la capa (velocidad, potencia, pasadas, mostrar, salida).
- En la tabla de capas, **arrastra la celda del color** hacia arriba o abajo para cambiar el orden de ejecución. Doble clic en el color abre los parámetros. **Seleccionar trazos** marca en el lienzo todos los trazos de la capa elegida.
- **Los parámetros de cada color se guardan solos**, apenas los cambias, en la tabla o en el diálogo de la capa. Quedan como predeterminados para siempre: al cerrar y abrir CutCAM, o al asignar ese color a otro trazo, ya vienen puestos.
- Los ajustes de grabado de imagen también se recuerdan: una imagen nueva toma los últimos que usaste.

### Mostrar y Salida

En la tabla de capas:
- **Mostrar:** oculta o muestra en el lienzo los trazos de ese color. Ocultos no se ven ni se pueden seleccionar, pero **siguen saliendo al láser** si *Salida* está marcada.
- **Salida:** si está desmarcada, esa capa no se envía al láser ni se exporta. En el lienzo se dibuja punteada.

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

## Unidades de velocidad

Abajo a la derecha (*Velocidad en:*) se cambia entre **mm/min** y **mm/s**. La elección se recuerda.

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
- **Intervalo:** distancia entre líneas. Con la Falcon 5W, 0.1 mm (≈254 DPI) es un buen punto de partida.
- **Brillo, contraste e invertir:** para preparar la imagen sin salir del programa.
- **Bidireccional:** graba en ida y vuelta, así tarda la mitad.
- **Overscan:** distancia que el cabezal sigue de largo a cada lado de la línea para acelerar y frenar sin quemar más los bordes.

**Antes de grabar:**
- Las imágenes se graban antes que las capas vectoriales.
- Deja libres unos milímetros a la izquierda y a la derecha (el overscan).
- Valores de partida en madera: 3000 mm/min al 40–60 %. Ajústalos con una prueba.

## Trabajar desde la tarjeta SD/TF (sin cable)

**Exportar G-code** guarda el archivo listo para la tarjeta de la Falcon:
- Usa **coordenadas absolutas**: el trabajo queda en la cama en la misma posición que en pantalla. Es lo que exige Creality para trabajar desde la tarjeta.
- Escribe al inicio la línea `; Bounds: X… Y… to X… Y…`, en el mismo formato que LightBurn. Con ella la Falcon hace el **encuadre con el primer pulso** del botón y **corta con el segundo**.
- Los comentarios van siempre en su propia línea, como los escribe LightBurn.

Pasos:
1. Copia el `.gcode` a la raíz de la tarjeta. La máquina lee el más reciente, así que es mejor dejar solo uno.
2. Enciende la máquina con el cabezal en el origen (esquina inferior izquierda).
3. Primer pulso: encuadre. Segundo pulso: corte.

## Cómo corta

- Primero las figuras interiores y después el contorno exterior, para que la pieza no se suelte antes de tiempo.
- Ordena los trazos por cercanía para reducir los desplazamientos en vacío.
- Usa `M4` (potencia dinámica) en modo láser `$32=1`. Al conectar, el programa lee `$30` y `$32` de la máquina y avisa si el modo láser está desactivado.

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

## Pendiente para próximas versiones

- Relleno de áreas vectoriales
- Biblioteca de materiales
- Guardar y abrir proyectos
- Test de potencia y velocidad
- Texto directo en el lienzo
