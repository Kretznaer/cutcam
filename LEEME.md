# LaserPy

Programa propio para cortar, marcar y grabar imágenes con láseres GRBL, pensado para la **Creality Falcon 5W**.

## Instalación

Requiere Python 3.8 o superior.

```bash
pip install -r requirements.txt
python3 laserpy.py
```

**Linux:** para poder usar el puerto USB, agrega tu usuario al grupo `dialout` y cierra e inicia sesión:

```bash
sudo usermod -aG dialout $USER
```

El láser aparecerá como `/dev/ttyUSB0` o `/dev/ttyACM0`.

**Windows:** si no aparece ningún puerto COM, instala el driver CH340.

## Instalar desde Git y actualizar

```bash
git clone https://github.com/TU_USUARIO/laserpy.git
cd laserpy
bash instalar.sh
```

Para recibir los cambios nuevos tienes dos opciones:
- En el programa, pulsa **Actualizar**. Revisa si hay cambios, te los muestra y los instala; luego reinicias LaserPy.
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

## Dibujar en el área de trabajo

**Herramientas** (barra de la izquierda):

| Atajo | Herramienta | Shift |
|---|---|---|
| `V` | Seleccionar | — |
| `L` | Línea | ángulos de 45° |
| `P` | Polilínea | — |
| `R` | Rectángulo | cuadrado |
| `E` | Elipse | círculo |
| `G` | Polígono (eliges el número de lados) | — |
| `T` | Texto (cualquier fuente instalada, altura en mm) | — |

**Polilínea:** clic en cada punto. Termina con doble clic, Enter o clic derecho. Haz clic en el primer punto para cerrarla.

**Imán 1 mm:** ajusta los puntos a la cuadrícula.

**Esc:** cancela lo que estás dibujando.

**Paleta de colores** (barra inferior):
- Elige el color con el que se dibuja.
- Si hay objetos seleccionados, los pasa a ese color, es decir, a esa capa.

## Escalar

En el panel *Objeto seleccionado*:
- **Mantener proporción activado:** al cambiar el ancho o el alto, el otro se ajusta solo.
- **Mantener proporción desactivado:** el ancho y el alto se cambian por separado (deformar).
- **Escalar %:** escala proporcional por porcentaje.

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

Botón **Modo oscuro** en la barra superior. Se recuerda para la próxima vez.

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
