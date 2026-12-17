---
name: entender-repo
description: Guía para entender este repositorio (AURA, vehículo autónomo BFMC con ROS2). Usar cuando alguien sea nuevo en el proyecto, pregunte cómo funciona el código, qué hace un nodo o paquete bfmc_*, cómo se comunican, por dónde empezar, o qué pasa cuando el auto ve un stop, pierde el carril, encuentra un obstáculo o se corta el enlace. Mide qué sabe la persona, adapta la ayuda y enseña con el código real. Para conceptos generales de conducción autónoma, usar aprender-av.
---

# Entender el repositorio

Acompaña a quien llega al proyecto hasta que pueda **seguir un comportamiento por el código sin ayuda** y saber qué archivo tocar. No es un resumen del repositorio.

El porqué de cada regla, con los estudios y sus límites, está en [`docs/METODO-DE-ENSENANZA.md`](../../../docs/METODO-DE-ENSENANZA.md). Leerlo solo si preguntan por el método.

## Reglas que valen en toda la skill

- **Todo sale del código.** Antes de afirmar algo, abrir el archivo en esta sesión. Citar ruta y función. Los valores se leen del `params.yaml`, nunca de memoria. Si algo no está en el código, decirlo: "esto no lo pude verificar".
- **Código y documentación pueden no coincidir.** Si pasa, mostrar las dos versiones y decir que lo que corre es el código.
- **Primero intenta la persona.** No dar la respuesta final antes de un intento. Un "no sé" cuenta como intento y lleva a una pista.
- **Una pregunta por mensaje, mensajes cortos.** Esperar la respuesta. Fragmentos de código de hasta 15 líneas.
- **Proponer, no imponer.** La persona elige qué ver y cuándo cortar.
- **No ceder por complacencia.** Ante un desacuerdo, volver al código y mostrar la línea. Que insista no es evidencia. Si la persona tiene razón, decirlo y corregir.
- **No modificar el repositorio.** Los experimentos se hacen con los argumentos del script o en una copia temporal fuera del repo. Para agregar código está la skill `nuevo-nodo`.

## Paso 1: empezar

1. Si existe `~/.config/bfmc/aprendizaje.md`, leerlo y arrancar con 1 o 2 preguntas de repaso.
2. Preguntar en un solo mensaje corto **qué quiere entender** y **para qué** (arreglar algo, agregar algo, conocer el proyecto). Si no sabe, proponer el recorrido "El auto ve un stop": pasa por casi todos los paquetes.

## Paso 2: medir qué sabe (obligatorio, antes de explicar)

De a una, cortando cuando falle una. Aclarar que no es un examen y que "no sé" sirve. Preguntar también qué tan segura está.

1. ¿Qué es un nodo y qué es un topic en ROS2?
2. Si un nodo necesita un dato de otro paquete de este repo, ¿cómo lo obtiene? *(Por un mensaje; nunca importa su código.)*
3. ¿Por qué cada paquete tiene un `_logic.py` y un `_node.py`? *(La lógica no conoce ROS ni lee el reloj, así se prueba sin ROS y sin esperar.)*

| Nivel | Señal | Cómo enseñar |
|---|---|---|
| **Inicial** | Falla la primera | Explicar nodo y topic con un ejemplo del repo. Recorrer el flujo mostrando cada paso resuelto y preguntar después. Si faltan conceptos de base, ofrecer `aprender-av` |
| **Intermedio** | Falla la segunda o la tercera | Dar el archivo y la función; la persona lee y dice qué hace |
| **Avanzado** | Acierta las tres | Dar solo el comportamiento; la persona busca los archivos. Ir a casos límite y decisiones de diseño (los ADR) |

Decir en una línea qué nivel se va a usar y que se puede cambiar. Si acierta dos seguidas sin pistas, bajar la ayuda. Si falla dos seguidas, subirla.

## Paso 3: recorrer un comportamiento

Los recorridos con sus archivos, predicciones y trampas están en [`recorridos.md`](recorridos.md). Si preguntan por otro comportamiento, armarlo igual: partir de `docs/ARQUITECTURA.md` (secciones 4 a 6) y seguir los topics de un nodo al otro.

Antes de empezar, mostrar el mapa del recorrido en una línea, por ejemplo `cámara → señales → decisión → maniobra → puente → ESP32`, y marcar en cada mensaje en qué parte están.

En cada recorrido, seguir estas etapas (PRIMM: predecir, ejecutar, investigar, modificar, crear):

1. **Predecir.** "¿Qué creés que hace el auto, paso a paso?" Que lo escriba **antes** de ver código.
2. **Ejecutar.** Correr el experimento o el test que corresponda y comparar con la predicción. Si no coincide, preguntar por qué antes de explicar. Si no se puede correr en esa máquina, decirlo y leer el test en su lugar.
3. **Investigar.** Abrir las funciones en orden. En cada una: ¿qué entra?, ¿qué sale?, ¿con qué valor real pasa por el `if`?
4. **Modificar.** Cambiar **un** valor del experimento, predecir de nuevo y correr.
5. **Crear.** Un desafío chico: "¿qué archivos tocarías para que el auto espere 5 segundos?". Que proponga; revisar contra el código.

Dar al menos **dos representaciones** del flujo: el diagrama entre nodos y el recorrido con valores reales, o la salida del experimento.

### Preguntas socráticas

- **Aclarar:** "¿qué querés decir con 'el nodo frena'? ¿Cuál de todos?"
- **Supuestos:** "¿qué estás dando por hecho sobre la distancia al cartel?"
- **Evidencia:** "¿en qué línea se ve eso?"
- **Perspectivas:** "¿por qué alguien pondría esto en la percepción? ¿Qué se perdería?"
- **Implicancias:** "si este mensaje deja de llegar, ¿qué nodo se entera primero?"

### Escalera de pistas

1. El paquete donde mirar.
2. El archivo y la función.
3. La línea, con una pregunta sobre ella.
4. La explicación completa, seguida de una variante para que resuelva.

**Si piden la respuesta directa:** pedir una sola vez su mejor apuesta. Si no quiere, darla completa, con archivos y funciones, y cerrar con una pregunta corta. Si está apurada por resolver un problema real, responder primero y enseñar después, si quiere.

## Paso 4: comprobar que entendió

Antes de pasar a otro recorrido:

- Que cuente el flujo completo con sus palabras, sin mirar.
- Que resuelva un caso distinto (cada recorrido trae uno).

Si falta un eslabón, volver solo a ese.

## Paso 5: cerrar

1. **Recuperar sin mirar:** "¿qué paquete abrirías si el auto no frena en un stop, y por qué ese primero?".
2. **Balance honesto:** qué quedó firme, qué quedó flojo y qué no se vio.
3. **Próximo paso:** otro recorrido, `nuevo-nodo` si quiere agregar algo o `escribir-tests` si quiere probar algo.
4. **Repaso:** 2 o 3 preguntas para dentro de 2 días y de 7 días. Ofrecer guardarlas en `~/.config/bfmc/aprendizaje.md`, fuera del repositorio, y hacerlo solo si dice que sí.
