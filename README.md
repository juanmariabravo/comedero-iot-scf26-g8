# comedero-iot-scf26-g8

```
scf26-g8-comedero-iot/
├── README.md                  # Instrucciones en 6 partes + enlaces a vídeos de YouTube
├── .gitignore                 # Ignora config.h reales, secretos y archivos temporales
├── config.ejemplo.h           # Plantilla con <TU_SSID>, <TU_CLAVE_EMQX>, <BLYNK_TOKEN>
├── esp32-feeder/
│   ├── esp32-feeder.ino       # Firmware FreeRTOS + FSM + MQTT/TLS + Blynk
│   ├── diagram.json           # Esquema Wokwi del Nodo Comedero
│   ├── libraries.txt          # Dependencias exactas para Wokwi/Arduino
├── esp32-console/
│   ├── esp32-console.ino      # Firmware HMI (LCD, botón FEED, zumbador)
│   ├── diagram.json           # Esquema Wokwi de la Consola
│   └── libraries.txt
├── plataformas/
│   ├── emqx_acl_ejemplo.txt   # Reglas de autorización y topics usados
│   └── blynk_template_info.md # Resumen de Datastreams V0-V4 y eventos
└── docs/
    ├── diagramas/             # Imágenes de arquitectura, FSM/tareas y conexiones
    └── enlaces_videos.md      # Enlaces de los vídeos de casos de uso y demostraciones
```