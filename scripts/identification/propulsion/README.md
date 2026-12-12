# Vicon effective collective thrust estimator — v0.1 (offline)

Preparado el 12-12-2026. **No se ha usado ningún vuelo real. No se ha modificado GitHub.** La referencia numérica independiente en Python ha pasado; los archivos `.m` se han revisado estáticamente, pero no se han ejecutado por falta de MATLAB/Octave. El siguiente paso es ejecutar el harness en MATLAB antes de utilizarlo en datos reales. Base MATLAB R2019b+ (sin toolboxes); el script Python usa NumPy y SciPy.

## 1. Referencia del proyecto

Documento leído en modo de solo lectura: https://github.com/Jocasqui/geometry-aware-guidance-control/blob/feature/geometry-optimisation-v02/docs/geometry_optimisation_v02.md (blob `d376d4fd515f556e97d3612ffc2c0a4f53e1c208`). La señal `T_max` contiene cuatro salidas dinámicas, no el límite. El modelo de primer orden normalizado es `tau_i*dT_i/dt + T_i = K_i*u_i`, con `K_i=Act_Kp_i`, `tau_i=Act_Tp1_i`, `u_i in [0,1]`. Si las ganancias son positivas y la entrada normalizada, el techo estacionario *del modelo* es `sum(K_i)` para los cuatro motores a mando máximo. No implica que sea el techo físico ni que pueda alcanzarse simultáneamente con cualquier momento de control. El InitFcn nominal de 1.8639 N/motor y los 60.538 ms ilustrativos del documento no se adoptan como parámetros de este vuelo. No se ha leído el SLDD/SLX ni sus valores numéricos reales.

## 2. Archivos y ejecución

- `estimate_collective_thrust.m`: estimador, salida como estructura y tabla `series`.
- `vicon_align_frames.m`: sincronización conservadora de posición y actitud por frame entero común; preserva filas no emparejadas como NaN.
- `process_vicon_capture.m`: adaptador para tablas MATLAB o CSV planos con columnas explícitas.
- `fit_lateral_drag.m`: regresión exploratoria independiente para ejes x/y del cuerpo; no inventa la componente axial.
- `run_synthetic_validation.m`: comprobaciones físicas, gap, convención FRD, Euler/rotvec, paridad con Python, plots y sensibilidad de ventanas.
- `validate_reference.py`: genera fixtures reproducibles y ejecuta la referencia NumPy/SciPy independiente.
- `synthetic_racing.csv`, `synthetic_config.json`, `reference_noisy_0p16.csv`, `validation_results.json`: entradas y resultados **sintéticos exclusivamente**.

En MATLAB, desde esta carpeta:

```matlab
addpath(pwd);
report = run_synthetic_validation(true);
assert(strcmp(report.status,'PASS'));
```

La tolerancia de paridad con la referencia Python es 1e-5 N para trazas axial y transversal de la prueba ruidosa de 160 ms. Si falla cualquier prueba, investigar antes de procesar vuelos; no asumir que el PASS de Python implica el PASS de MATLAB. En Python, `python validate_reference.py` vuelve a generar los CSV/JSON sintéticos y comprueba los resultados, sin tocar GitHub.

## 3. Modelo y convenciones

- `V`: marco global Vicon. `O`: marco del objeto rígido. `W`: marco inercial, normalmente Z hacia arriba. `B`: marco cuerpo del dron.
- `R_WV` transforma vectores V->W; `R_OB` transforma B->O; `R_VO` es la orientación activa del objeto de Vicon. `R_WB=R_WV*R_VO*R_OB`. Las matrices deben ser rotaciones propias (det +1).
- `p_C^W=R_WV*(positionScale*p_O^V)+R_WB*r_OC_B`. La traslación constante entre V y W se omite porque no afecta derivadas. `r_OC_B` en metros va DESDE el origen Vicon HACIA el CoM, expresado en B.
- `thrustAxisB`: vector unitario, por ejemplo [0;0;1] para cuerpo z-arriba, [0;0;-1] para FRD. Verificar físicamente; no inferirlo del nombre de columnas. Eje común de todos los rotores; no válido para rotores basculantes sin extensión.
- `gW=[0;0;-9.80665]` m/s² por defecto; configurar si W es diferente.
- `F_ng=m*(a_C-gW)`; `bW=R_WB*thrustAxisB`; `T_eff=bW'*F_ng`; `Fperp=F_ng-bW*T_eff`.
- `T_eff=T_col+bW'*F_aero`, en vuelo libre. Si hay contacto u otras fuerzas, también contribuyen. Si se suministra un modelo `aeroForceW` o `aeroForceB` (Nx3 N, alineado con t), `T_corr=T_eff-bW'*F_aero_model`. Sin modelo, `T_corr` queda NaN. No se supone cero la fuerza axial por defecto ni se aplica clipping.
- Actitud: `quat_wxyz` [w,x,y,z] de rotación activa O->V, `euler_zyx_deg` o `euler_zyx_rad` [roll,pitch,yaw], Rz*Ry*Rx, o `rotvec_rad`/`rotvec_deg` [rx,ry,rz] eje por ángulo, rotación activa. Verificar en Tracker/exportación: columnas de rotación no necesariamente son Euler. Si la fuente expresa V->O, invertir antes; si es XYZW, reordenar antes. No interpretar ejes por intuición.

## 4. Procesar datos reales

La herramienta recibe `t` estrictamente creciente en segundos, posición Nx3 y actitud Nx3/Nx4 ya sincronizadas. No presupone la estructura de encabezados ni frecuencia de los archivos Vicon que todavía no se han recibido. Ejemplo **solo ilustrativo** (reemplazar masa, unidades y calibraciones; no son valores del dron real):

```matlab
cfg.massKg = 0.8; % REEMPLAZAR por masa real con batería/marcadores
cfg.positionScale = 1e-3; % SOLO si exportación en mm
cfg.attitudeFormat = 'quat_wxyz'; % VERIFICAR convención y orden
cfg.R_WV = eye(3); % SOLO si ambos marcos realmente coinciden
cfg.R_OB = eye(3); % SOLO si objeto y cuerpo realmente coinciden
cfg.r_OC_B = [0;0;0]; % SOLO si objeto está en CoM
cfg.thrustAxisB = [0;0;1]; % VERIFICAR dirección física
cfg.positionWindowS = .16;
cfg.attitudeWindowS = .06;
% t, p, q: arrays sincronizados, unidades declaradas arriba
out = estimate_collective_thrust(t,p,q,cfg);
writetable(out.series,'collective_thrust_estimate.csv');
plot(out.t_s,out.T_eff_N); grid on; xlabel('s'); ylabel('N');
```

Si hay dos tablas P/R con frame entero común, extraer columnas explícitamente (nombres ficticios, verificar):

```matlab
map.pFrame='Frame'; map.rFrame='Frame';
map.pCols={'X','Y','Z'}; map.rCols={'qw','qx','qy','qz'};
% fs: tasa real de captura verificada. P/R: tablas importadas con readtable
out=process_vicon_capture(P,R,fs,map,cfg);
```

Si hay subframes, usar índices compuestos verificados o timestamps reales. No sincronizar por orden de filas ni por proximidad sin auditar offset/latencia. Si P/R tienen relojes distintos, no usar el adaptador hasta establecer sincronización. `cfg.sampleValid` (Nx1 lógica en el orden final) puede excluir oclusión, calidad mala, contacto, despegue desde suelo, aterrizaje o choques. Las muestras excluidas y bordes insuficientes quedan NaN; `out.valid` indica dónde son válidas las derivadas. No se detectan automáticamente outliers finitos ni impactos: revisar calidad y residuos. Si se exporta velocidad, usarla como comprobación independiente de unidades, alineación y diferenciación; no asumir que es cruda o no filtrada. El estimador principal deriva posición por coherencia.

## 5. Filtrado y calidad

Ajuste local de orden 4 con pesos uniformes y ventana completa inicial 160 ms; usar 80/120/160/240 ms y comparar sobre intersección de muestras válidas. Derivadas analíticas del ajuste en el centro, usando tiempos reales. Orientación: alinear signos de cuaterniones dentro de segmentos, ajuste de orden 2 y ventana 60 ms, renormalizar. Esta aproximación local a SO(3) exige cambios angulares suficientemente pequeños por ventana; comparar 0/30/60 ms si hay giros bruscos. El filtro no es causal, no sirve para control en tiempo real. No cruza muestras inválidas ni huecos > `maxGapS` (por defecto 2.5 mediana dt). Requiere ventana completa, mínimo 9 muestras de posición y 5 de actitud, y condición de la matriz <=1e8. Ajustar según tasa y calidad de captura. No imputar orientación perdida. La respuesta del filtro puede borrar picos incluso sin fase nominal; usar la respuesta de amplitud en `validation_results.json` (solo diferenciador, regular 200 Hz). En vuelos reales no usar umbrales de error sintético como calibración de precisión. Estimar ruido a partir de capturas estacionarias, comparar filtros, comprobar gravedad y signos mediante hover. Para incertidumbre, propagar incertidumbres de masa, aceleración, orientación, lever arm, viento y modelo; no presentar el máximo de una serie ruidosa como límite.

Campos clave: `valid`, `segment`, `pW_m`, `vW_mps`, `aW_mps2`, `R_WB`, `forceW_N`, `forceB_N`, `T_eff_N`, `transverseW_N`, `transverseNorm_N`, `T_corr_N`, `correctedTransverseW_N`, `negativeEff`, `negativeCorr`. `negativeEff` conserva signos y marca posibles problemas; no recorta fuerzas. Los residuos pueden contener errores de calibración, aerodinámica lateral y fuerzas de contacto.

## 6. Aerodinámica e identificabilidad

`v_air^B=R_WB'*(vW-windW)`; candidato lateral `F_j=-d_j*v_air,j - q_j*abs(v_air,j)*v_air,j` para j=x,y, con rotores sobre +/- z. Los coeficientes lineales están en kg/s y cuadráticos kg/m. La función `fit_lateral_drag` requiere viento declarado (cero es hipótesis), máscaras de entrenamiento y test disjuntas, devuelve rango, condición de columnas normalizadas, coeficientes y RMSE; no obliga coeficientes positivos, marca negativos. Usar bloques de vuelos distintos preferentemente; si se divide una captura, separar por margen > ventana efectiva (ejemplo 300 ms). Rango completo no garantiza independencia física; comprobar excitación, incertidumbre, errores en regresores y generalización. No extrapolar a ejes, Reynolds, velocidades o configuraciones no ensayados. No deducir coeficientes axiales de los laterales sin un modelo físico adicional.

En la dirección axial, para cualquier delta(t), `T_col+delta` y `F_aero-bW*delta` dan la misma aceleración. Con Vicon solo no se identifican de forma única empuje puro, límites de actuadores ni ganancias/constantes temporales. La dinámica angular y el mixer pueden aportar restricciones si se conoce J, geometría, pares de reacción y aerodinámica, pero no sustituyen comandos medidos y no resuelven por sí solos la separación axial.

Referencia aerodinámica: Faessler, Franchi, Scaramuzza (2018), DOI 10.1109/LRA.2017.2776353. El modelo diagonal lineal+cuadrático aquí es un candidato exploratorio, no una reproducción exacta de ese artículo.

## 7. Señales para la siguiente identificación

Recuperar P/R originales, timestamps/frame/subframes, Hz, convención/formatos, indicadores de calidad, masa real y offset CoM, geometría de ejes/motores, identificadores de batería/hélices/ESC y vuelos. Para identificar `Act_Kp`, `Act_Tp1`: comandos finales de los cuatro motores (no solo sticks, setpoints o throttle colectivo), normalización y mapeo ESC, timestamps y sincronización (incluido retardo entre relojes). Tensión de batería bajo carga, RPM/eRPM con pares de polos verificados, corriente (preferentemente individual), IMU/giroscopio y orientación calibrada, temperatura, viento o velocidad aire cuando sea posible. Para máximo físico: ensayos de banco calibrados de empuje versus comando/RPM/voltaje (y condiciones de flujo), con limitación y protocolo de seguridad; los picos observados en vuelo no prueban saturación. Identificar con un modelo discreto exacto ZOH, retardos si son identificables, y validar en vuelos separados. Comparar predicciones a través de la misma cadena de estimación (o un modelo de medición) para evitar imputar el filtrado a la dinámica del motor. No cambiar `Act_Kp` ni `Act_Tp1` hasta validar contra datos reales y verificar el modelo original.

## 8. Resultado sintético realmente ejecutado

Consultar `validation_results.json`: Python PASS. Caso ruidoso, 160 ms: error RMS de empuje efectivo 0.15073 N, de empuje de rotor con corrección aerodinámica oracle 0.15070 N; sin corrección contra rotor 0.69752 N. La corrección utiliza fuerza verdadera **solo disponible en simulación**. No es prueba de que el modelo aero real esté identificado. El pico rotor sintético es 12.62283 N frente a suma de ganancias hipotética 20.6 N; muestra por qué vuelo observado y techo no son equivalentes. El escenario sintético no reproduce una pista ni pretende representar un vuelo profesional o sus límites. Referencia reproducible, no certificación experimental. No se ha ejecutado MATLAB ni Simulink.
