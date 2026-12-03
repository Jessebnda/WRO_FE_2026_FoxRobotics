# Banco 11 acomodos x ruidos con oráculo (gemelo rápido)
```
ACOM_N=6 ACOM_P=$(nproc) ACOM_OUT=<tag>.tsv python banco_nube/once.py .
python banco_nube/resumen.py banco_nube/res/<tag>.tsv
```
Determinismo: ±2-4 fallas en 66 entre repeticiones (ROUTE_PLAN_ASYNC). Referencia punta 9efabddb: 20-21/66, mediana 35.4 s.
