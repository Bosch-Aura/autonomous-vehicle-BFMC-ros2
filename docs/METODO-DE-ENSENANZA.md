# Método de enseñanza de las skills de aprendizaje

Por qué `aprender-av` y `entender-repo` enseñan como enseñan. Cada regla de las skills sale de un estudio publicado o está marcada como decisión nuestra.

## En una frase

Las skills miden qué sabe la persona, le dan más o menos ayuda según eso, le hacen intentar antes de explicar y comprueban que entendió antes de avanzar.

## Qué técnica se usa y qué la respalda

| Técnica | Cómo se ve en la skill | Evidencia |
|---|---|---|
| **Adaptar la ayuda al conocimiento previo** | Diagnóstico inicial. Quien recién empieza recibe ejemplos resueltos; quien ya sabe recibe problemas con poca ayuda | Metaanálisis con 5.924 participantes: con poco conocimiento previo se aprende más con mucha ayuda (d = 0,505); con mucho conocimiento previo, con poca ayuda (d = -0,428) [1] |
| **Práctica de recuperación** | Preguntas sin mirar el material, al empezar, durante y al cerrar | Una de las dos técnicas con utilidad alta entre las 10 revisadas [2] |
| **Práctica distribuida** | Al cerrar se proponen fechas de repaso y la sesión siguiente arranca por lo viejo | La otra técnica con utilidad alta [2] |
| **Autoexplicación** | "Explicalo con tus palabras", "¿por qué pasa eso?" | Metaanálisis de 64 trabajos con casi 6.000 participantes: efecto medio g = 0,55 [3] |
| **Pistas en vez de respuestas** | Escalera de pistas: la solución completa es el último escalón | Experimento con casi 1.000 estudiantes: con un chat de IA común rindieron 17 % peor en el examen sin IA; con un tutor que daba pistas, ese daño casi desapareció [4] |
| **Predecir, ejecutar, investigar, modificar, crear (PRIMM)** | Así se lee código en `entender-repo` | 493 estudiantes de 11 a 14 años, con grupo de control: mejor resultado en la prueba final [5] |
| **Tutor de IA diseñado con criterios pedagógicos** | El conjunto de la skill | Ensayo aleatorizado en Harvard (N = 194): aprendieron más y en menos tiempo que en una clase de aprendizaje activo [6] |

## Y el método socrático

Es la forma de conversar de las dos skills: preguntar, dejar que la persona intente y recién después confirmar o corregir. Las preguntas siguen los tipos de Paul y Elder: aclarar, revisar supuestos, pedir evidencia, buscar otras perspectivas y ver implicancias.

Lo que respalda esa forma de conversar son sus componentes: hacer explicar [3], hacer recuperar de memoria [2] y dar pistas en vez de respuestas [4].

**No se usa puro.** A alguien que no sabe nada de un tema, una cadena de preguntas lo deja adivinando. Por el resultado de [1], con quien recién empieza la skill primero muestra un ejemplo resuelto y después pregunta.

## Qué no hacemos: estilos de aprendizaje

Las skills no preguntan si alguien es "visual" o "auditivo". Se adaptan a **lo que la persona ya sabe**. Los conceptos se muestran de más de una forma (palabras, números, diagrama, código) para todas las personas por igual.

## Límites: qué se puede afirmar y qué no

- **Se puede decir:** "las skills aplican técnicas de enseñanza con evidencia publicada".
- **No se puede decir todavía:** "está comprobado que estas skills enseñan mejor". No se midieron con estudiantes.
- El estudio de PRIMM es con chicos de 11 a 14 años que aprendían a programar, no con universitarios que leen un repositorio.
- En [4], el tutor con pistas evitó el daño, pero en el examen rindió parecido al grupo sin IA: no lo superó.
- En [6] el tutor era de física y lo prepararon docentes. El resultado no se traslada solo a esta skill.
- **Decisiones nuestras, sin un estudio que fije el número:** 3 preguntas de diagnóstico, 4 escalones de pistas, y repasar a los 2 y a los 7 días.

## Cómo medir si funcionan

1. Elegir entre 5 y 10 personas que no conozcan el proyecto.
2. Tomar una prueba corta antes de usar la skill (por ejemplo, 6 preguntas de [`areas.md`](../.claude/skills/aprender-av/areas.md)).
3. Una sesión de 30 a 40 minutos con la skill.
4. La misma prueba al terminar y otra vez a la semana, sin IA ni apuntes.
5. Comparar los tres puntajes. Para saber si la skill aporta más que leer la documentación, hace falta un segundo grupo que solo lea.

## Referencias

1. Tetzlaff, L., Simonsmeier, B., Peters, T. y Brod, G. (2025). A cornerstone of adaptivity: A meta-analysis of the expertise reversal effect. *Learning and Instruction, 98*, 102142. <https://d-nb.info/1398457086/34>
2. Dunlosky, J., Rawson, K. A., Marsh, E. J., Nathan, M. J. y Willingham, D. T. (2013). Improving Students' Learning With Effective Learning Techniques. *Psychological Science in the Public Interest*. <https://doi.org/10.1177/1529100612453266>
3. Bisra, K., Liu, Q., Nesbit, J. C., Salimi, F. y Winne, P. H. (2018). Inducing Self-Explanation: a Meta-Analysis. *Educational Psychology Review, 30*, 703-725. <https://doi.org/10.1007/s10648-018-9434-x>
4. Bastani, H., Bastani, O., Sungu, A., Ge, H., Kabakcı, Ö. y Mariman, R. (2025). Generative AI without guardrails can harm learning: Evidence from high school mathematics. *PNAS, 122*(26). <https://doi.org/10.1073/pnas.2422633122>
5. Sentance, S., Waite, J. y Kallia, M. (2019). Teaching computer programming with PRIMM: a sociocultural perspective. *Computer Science Education, 29*(2-3), 136-176. <https://qmro.qmul.ac.uk/xmlui/handle/123456789/57800>
6. Kestin, G., Miller, K., Klales, A., Milbourne, T. y Ponti, G. (2025). AI tutoring outperforms in-class active learning: an RCT introducing a novel research-based design in an authentic educational setting. *Scientific Reports, 15*, 17458. <https://doi.org/10.1038/s41598-025-97652-6>
