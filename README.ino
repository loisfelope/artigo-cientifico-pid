#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <LittleFS.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <IRremoteESP8266.h>
#include <IRrecv.h>
#include <IRsend.h>
#include <IRutils.h>

// Credenciais da rede Wi-Fi local
const char* ssid = "IFG-IoT";
const char* password = "iotWifiGs";

ESP8266WebServer server(80);

// Definição dos pinos no Wemos D1 (ESP8266)
const uint16_t PINO_RECEPTOR     = D1; // Receptor VS1838B
const uint16_t PINO_EMISSOR      = D2; // LED Emissor IR
const uint16_t PINO_DS18B20      = D4; // Sensor de Temperatura
const uint16_t PINO_LED_VERMELHO = D5; // Indica: Pronto para copiar o codigo
const uint16_t PINO_LED_AZUL     = D6; // Indica: Codigo do controle copiado
const uint16_t PINO_LED_VERDE    = D7; // Indica: Sistema pronto para uso

// Parâmetros do receptor e emissor infravermelho
const uint16_t TAMANHO_BUFFER = 1024;
const uint8_t  TEMPO_LIMITE   = 80;
const uint16_t MAX_PULSOS_RAW = 450;

IRrecv irrecv(PINO_RECEPTOR, TAMANHO_BUFFER, TEMPO_LIMITE, true);
IRsend irsend(PINO_EMISSOR);
decode_results results;

OneWire oneWire(PINO_DS18B20);
DallasTemperature sensoresTemp(&oneWire);

// Lista das 14 funcionalidades do controle Elgin
const int TOTAL_BOTOES = 14;
const char* NOMES_BOTOES[TOTAL_BOTOES] = {
  "01. Ligar (Power ON)",
  "02. Desligar (Power OFF)",
  "03. Temp 18 C (Frio)",
  "04. Temp 20 C (Frio)",
  "05. Temp 22 C (Frio)",
  "06. Temp 24 C (Frio)",
  "07. Modo Refrigerar (Cool)",
  "08. Modo Ventilar (Fan)",
  "09. Modo Desumidificar (Dry)",
  "10. Velocidade Baixa",
  "11. Velocidade Alta / Turbo",
  "12. Oscilar Aletas (Swing)",
  "13. Modo Dormir (Sleep)",
  "14. Timer / Visor"
};

struct ComandoIR {
  int protocolo;
  uint64_t codigo;
  uint16_t bits;
  uint8_t state[kStateSizeMax];
  uint16_t rawLen;
  uint16_t rawData[MAX_PULSOS_RAW];
  bool gravado;
};

bool botoesGravados[TOTAL_BOTOES];
String detalhesBotoes[TOTAL_BOTOES];
int gravandoIndice = -1;
String statusSistema = "Pronto. Escolha um botao para copiar ou emitir.";

// Controle temporizado dos LEDs indicadores
bool mostrarLedAzulCopiado = false;
unsigned long tempoInicioLedAzul = 0;
const unsigned long DURACAO_LED_AZUL = 3000; // LED azul permanece aceso por 3 segundos

// Variáveis do Controlador PID e Automação Térmica
const double SETPOINT_TEMP = 30.0;
double Kp = 18.0, Ki = 0.4, Kd = 6.0;
double erroAnterior = 0.0, integral = 0.0, saidaPID = 0.0;

float temperaturaAtual = 0.0;
bool arCondicionadoLigado = false;
bool modoAutomaticoPID = true;

unsigned long tempoAnteriorCiclo = 0;
const unsigned long intervaloCiclo = 2000;
unsigned long tempoUltimoDisparoPID = 0;

bool temAlgumBotaoGravado() {
  for (int i = 0; i < TOTAL_BOTOES; i++) {
    if (botoesGravados[i]) return true;
  }
  return false;
}

void atualizarLEDsStatus() {
  if (mostrarLedAzulCopiado) {
    if (millis() - tempoInicioLedAzul < DURACAO_LED_AZUL) {
      digitalWrite(PINO_LED_VERMELHO, LOW);
      digitalWrite(PINO_LED_AZUL, HIGH);
      digitalWrite(PINO_LED_VERDE, LOW);
      return;
    } else {
      mostrarLedAzulCopiado = false;
    }
  }

  if (gravandoIndice >= 0) {
    // LED Vermelho: pronto para copiar o sinal do controle
    digitalWrite(PINO_LED_VERMELHO, HIGH);
    digitalWrite(PINO_LED_AZUL, LOW);
    digitalWrite(PINO_LED_VERDE, LOW);
  } else if (temAlgumBotaoGravado()) {
    // LED Verde: codigo salvo e sistema pronto para uso
    digitalWrite(PINO_LED_VERMELHO, LOW);
    digitalWrite(PINO_LED_AZUL, LOW);
    digitalWrite(PINO_LED_VERDE, HIGH);
  } else {
    digitalWrite(PINO_LED_VERMELHO, LOW);
    digitalWrite(PINO_LED_AZUL, LOW);
    digitalWrite(PINO_LED_VERDE, LOW);
  }
}

String caminhoArquivo(int idx) {
  return "/btn_" + String(idx) + ".bin";
}

void atualizarResumoBotoes() {
  ComandoIR temp;
  for (int i = 0; i < TOTAL_BOTOES; i++) {
    String arq = caminhoArquivo(i);
    if (LittleFS.exists(arq)) {
      File f = LittleFS.open(arq, "r");
      if (f && f.read((uint8_t*)&temp, sizeof(ComandoIR)) == sizeof(ComandoIR) && temp.gravado) {
        botoesGravados[i] = true;
        decode_type_t prot = (decode_type_t)temp.protocolo;
        if (prot == UNKNOWN) {
          detalhesBotoes[i] = "RAW (" + String(temp.rawLen) + " pulsos)";
        } else if (hasACState(prot)) {
          detalhesBotoes[i] = typeToString(prot) + " (" + String(temp.bits) + " bits)";
        } else {
          detalhesBotoes[i] = typeToString(prot) + " | 0x" + uint64ToString(temp.codigo, 16);
        }
      } else {
        botoesGravados[i] = false;
        detalhesBotoes[i] = "Nao gravado";
      }
      if (f) f.close();
    } else {
      botoesGravados[i] = false;
      detalhesBotoes[i] = "Nao gravado";
    }
  }
}

void salvarBotaoFlash(int idx, ComandoIR &cmd) {
  File f = LittleFS.open(caminhoArquivo(idx), "w");
  if (f) {
    f.write((uint8_t*)&cmd, sizeof(ComandoIR));
    f.close();
    atualizarResumoBotoes();
  }
}

void emitirBotao(int idx, bool origemManual) {
  if (idx < 0 || idx >= TOTAL_BOTOES || !botoesGravados[idx]) {
    statusSistema = "Erro: Botao ainda nao foi gravado na memoria.";
    return;
  }

  ComandoIR cmd;
  File f = LittleFS.open(caminhoArquivo(idx), "r");
  if (!f) return;
  f.read((uint8_t*)&cmd, sizeof(ComandoIR));
  f.close();

  irrecv.disableIRIn();
  decode_type_t prot = (decode_type_t)cmd.protocolo;

  if (prot == UNKNOWN) {
    irsend.sendRaw(cmd.rawData, cmd.rawLen, 38);
  } else if (hasACState(prot)) {
    irsend.send(prot, cmd.state, cmd.bits / 8);
  } else {
    irsend.send(prot, cmd.codigo, cmd.bits);
  }

  delay(80);
  irrecv.enableIRIn();

  if (idx == 1) {
    arCondicionadoLigado = false;
  } else {
    arCondicionadoLigado = true;
  }

  if (origemManual) {
    modoAutomaticoPID = false;
  }

  statusSistema = "Emitido: " + String(NOMES_BOTOES[idx]);
  Serial.println(statusSistema);
}

String gerarJSONEstado() {
  String estadoLed = "INATIVO (Nenhum botao gravado)";
  if (mostrarLedAzulCopiado) {
    estadoLed = "AZUL (Codigo Copiado)";
  } else if (gravandoIndice >= 0) {
    estadoLed = "VERMELHO (Pronto para Copiar)";
  } else if (temAlgumBotaoGravado()) {
    estadoLed = "VERDE (Pronto para Uso)";
  }

  String json = "{";
  json += "\"temp\":" + String(temperaturaAtual, 2) + ",";
  json += "\"arLigado\":" + String(arCondicionadoLigado ? "true" : "false") + ",";
  json += "\"pidAuto\":" + String(modoAutomaticoPID ? "true" : "false") + ",";
  json += "\"pidVal\":" + String(saidaPID, 1) + ",";
  json += "\"gravando\":" + String(gravandoIndice) + ",";
  json += "\"ledEstado\":\"" + estadoLed + "\",";
  json += "\"status\":\"" + statusSistema + "\",";
  json += "\"botoes\":[";
  for (int i = 0; i < TOTAL_BOTOES; i++) {
    if (i > 0) json += ",";
    json += "{\"id\":" + String(i) + ",";
    json += "\"nome\":\"" + String(NOMES_BOTOES[i]) + "\",";
    json += "\"ok\":" + String(botoesGravados[i] ? "true" : "false") + ",";
    json += "\"det\":\"" + detalhesBotoes[i] + "\"}";
  }
  json += "]}";
  return json;
}

const char PAGINA_HTML[] PROGMEM = R"=====(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Controle Elgin Local - Wemos D1</title>
  <style>
    :root {
      --bg: #0f172a; --card: #1e293b; --border: #334155;
      --text: #f8fafc; --muted: #94a3b8; --blue: #38bdf8;
      --green: #10b981; --amber: #f59e0b; --red: #ef4444;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; font-family: 'Segoe UI', Roboto, Arial, sans-serif; }
    body { background: var(--bg); color: var(--text); padding: 16px; display: flex; justify-content: center; }
    .container { width: 100%; max-width: 860px; }
    .header { background: var(--card); border: 1px solid var(--border); border-radius: 14px; padding: 18px; margin-bottom: 16px; }
    .header h1 { font-size: 1.25rem; margin-bottom: 6px; }
    .status-box { background: #0b1120; border: 1px solid var(--border); border-radius: 8px; padding: 10px; margin-top: 10px; font-size: 0.9rem; color: var(--blue); font-weight: 600; }
    .status-box.gravando { color: var(--red); border-color: var(--red); }
    .top-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 14px; margin-bottom: 16px; }
    .card { background: var(--card); border: 1px solid var(--border); border-radius: 12px; padding: 16px; }
    .card-title { font-size: 0.78rem; text-transform: uppercase; color: var(--muted); font-weight: 700; margin-bottom: 8px; }
    .big-val { font-size: 2.1rem; font-weight: 700; color: var(--blue); }
    .grid-btns { display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 12px; }
    .btn-card { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 14px; display: flex; flex-direction: column; justify-content: space-between; }
    .btn-card.ativo { border-color: var(--red); }
    .btn-nome { font-size: 0.95rem; font-weight: 700; margin-bottom: 4px; }
    .btn-det { font-size: 0.78rem; color: var(--muted); font-family: monospace; margin-bottom: 12px; }
    .row { display: flex; gap: 8px; }
    button { flex: 1; padding: 8px; border: none; border-radius: 7px; font-weight: 700; cursor: pointer; font-size: 0.82rem; }
    .b-copy { background: var(--amber); color: #0f172a; }
    .b-send { background: var(--green); color: #0f172a; }
    .b-send:disabled { background: var(--border); color: var(--muted); cursor: not-allowed; }
    .b-pid { background: var(--blue); color: #0f172a; margin-top: 10px; width: 100%; }
    .footer { margin-top: 18px; text-align: right; }
    .b-clear { background: var(--red); color: #ffffff; padding: 10px 16px; width: auto; }
  </style>
</head>
<body>
  <div class="container">
    <div class="header">
      <h1>Controle de Climatizacao Elgin — Rede Local (IFG-IoT)</h1>
      <p style="font-size:0.82rem; color:var(--muted);">Servidor Web Local Embarcado no Wemos D1</p>
      <div class="status-box" id="msg">Sincronizando...</div>
    </div>

    <div class="top-grid">
      <div class="card">
        <div class="card-title">Temperatura (DS18B20)</div>
        <div class="big-val" id="temp">--.-- &deg;C</div>
      </div>
      <div class="card">
        <div class="card-title">Sinalizacao dos LEDs Fisicos</div>
        <div id="led-st" style="font-weight:700; font-size:1.05rem; color:var(--green);">--</div>
      </div>
      <div class="card">
        <div class="card-title">Controle Automatico PID (30 &deg;C)</div>
        <div id="pid-st" style="font-weight:700; font-size:1.05rem;">Ativo</div>
        <button class="b-pid" id="btn-pid" onclick="alternarPID()">Alternar Modo PID</button>
      </div>
    </div>

    <div class="grid-btns" id="lista"></div>

    <div class="footer">
      <button class="b-clear" onclick="limparTudo()">Apagar Todos os Codigos Salvos</button>
    </div>
  </div>

  <script>
    let pidAtivo = true;
    function copiar(id) { fetch('/copiar?id=' + id).then(() => atualizar()); }
    function emitir(id) { fetch('/emitir?id=' + id).then(() => atualizar()); }
    function alternarPID() { fetch('/pid?modo=' + (pidAtivo ? 'off' : 'on')).then(() => atualizar()); }
    function limparTudo() {
      if (confirm('Deseja apagar todos os 14 botoes gravados na memoria?')) {
        fetch('/limpar').then(() => atualizar());
      }
    }

    function atualizar() {
      fetch('/dados')
        .then(r => r.json())
        .then(d => {
          pidAtivo = d.pidAuto;
          const m = document.getElementById('msg');
          m.innerText = d.status;
          m.className = 'status-box' + (d.gravando >= 0 ? ' gravando' : '');

          document.getElementById('temp').innerHTML = (d.temp <= -127) ? 'Erro' : d.temp.toFixed(2) + ' &deg;C';
          document.getElementById('led-st').innerText = d.ledEstado;
          document.getElementById('pid-st').innerText = d.pidAuto
            ? 'ATIVO (Esforco: ' + d.pidVal.toFixed(0) + '%)'
            : 'PAUSADO (Controle Manual)';
          document.getElementById('btn-pid').innerText = d.pidAuto ? 'Pausar PID Automatico' : 'Ativar PID Automatico';

          const lista = document.getElementById('lista');
          lista.innerHTML = '';
          d.botoes.forEach(b => {
            const grav = (d.gravando === b.id);
            const div = document.createElement('div');
            div.className = 'btn-card' + (grav ? ' ativo' : '');
            div.innerHTML = `
              <div>
                <div class="btn-nome">${b.nome}</div>
                <div class="btn-det">${b.det}</div>
              </div>
              <div class="row">
                <button class="b-copy" onclick="copiar(${b.id})">${grav ? 'Aguardando...' : 'Copiar'}</button>
                <button class="b-send" onclick="emitir(${b.id})" ${b.ok ? '' : 'disabled'}>Emitir</button>
              </div>
            `;
            lista.appendChild(div);
          });
        });
    }
    setInterval(atualizar, 1000);
    window.onload = atualizar;
  </script>
</body>
</html>
)=====";

void setup() {
  Serial.begin(115200);

  // Configura os 3 LEDs indicadores como saída e inicia apagados
  pinMode(PINO_LED_VERMELHO, OUTPUT);
  pinMode(PINO_LED_AZUL, OUTPUT);
  pinMode(PINO_LED_VERDE, OUTPUT);
  digitalWrite(PINO_LED_VERMELHO, LOW);
  digitalWrite(PINO_LED_AZUL, LOW);
  digitalWrite(PINO_LED_VERDE, LOW);

  LittleFS.begin();
  atualizarResumoBotoes();

  sensoresTemp.begin();
  sensoresTemp.requestTemperatures();
  temperaturaAtual = sensoresTemp.getTempCByIndex(0);

  irsend.begin();
  irrecv.enableIRIn();

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Conectando a rede IFG-IoT");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nConectado com sucesso! Acesse no navegador o IP:");
  Serial.println(WiFi.localIP());

  atualizarLEDsStatus();

  server.on("/", []() {
    server.send_P(200, "text/html", PAGINA_HTML);
  });

  server.on("/dados", []() {
    server.send(200, "application/json", gerarJSONEstado());
  });

  server.on("/copiar", []() {
    if (server.hasArg("id")) {
      int id = server.arg("id").toInt();
      if (id >= 0 && id < TOTAL_BOTOES) {
        irrecv.resume();
        gravandoIndice = id;
        mostrarLedAzulCopiado = false;
        atualizarLEDsStatus(); // Acende o LED Vermelho (D5)
        statusSistema = "LED VERMELHO ATIVO: Aponte o controle Elgin para D1 e aperte " + String(NOMES_BOTOES[id]);
      }
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/emitir", []() {
    if (server.hasArg("id")) {
      int id = server.arg("id").toInt();
      emitirBotao(id, true);
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/pid", []() {
    if (server.hasArg("modo")) {
      String modo = server.arg("modo");
      if (modo == "on") {
        modoAutomaticoPID = true;
        erroAnterior = 0.0;
        integral = 0.0;
        statusSistema = "Controle automatico PID (30 C) ATIVADO.";
      } else {
        modoAutomaticoPID = false;
        statusSistema = "Controle automatico PID PAUSADO (Modo Manual).";
      }
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/limpar", []() {
    for (int i = 0; i < TOTAL_BOTOES; i++) {
      String arq = caminhoArquivo(i);
      if (LittleFS.exists(arq)) {
        LittleFS.remove(arq);
      }
    }
    atualizarResumoBotoes();
    gravandoIndice = -1;
    mostrarLedAzulCopiado = false;
    atualizarLEDsStatus();
    statusSistema = "Todos os codigos foram apagados da memoria.";
    server.send(200, "text/plain", "OK");
  });

  server.begin();
}

void loop() {
  server.handleClient();
  atualizarLEDsStatus();
  unsigned long agora = millis();

  // 1. Captura do sinal infravermelho no receptor D1
  if (irrecv.decode(&results)) {
    if (gravandoIndice >= 0 && results.rawlen > 15) {
      ComandoIR novoCmd;
      memset(&novoCmd, 0, sizeof(ComandoIR));

      novoCmd.protocolo = (int)results.decode_type;
      novoCmd.bits      = results.bits;
      novoCmd.codigo    = results.value;
      novoCmd.rawLen    = 0;

      if (results.decode_type == UNKNOWN) {
        uint16_t len = results.rawlen - 1;
        if (len > MAX_PULSOS_RAW) len = MAX_PULSOS_RAW;
        for (uint16_t i = 1; i <= len; i++) {
          novoCmd.rawData[i - 1] = results.rawbuf[i] * kRawTick;
        }
        novoCmd.rawLen = len;
      } else if (hasACState(results.decode_type)) {
        uint16_t nbytes = results.bits / 8;
        if (nbytes <= kStateSizeMax) {
          memcpy(novoCmd.state, results.state, nbytes);
        }
      }

      novoCmd.gravado = true;
      salvarBotaoFlash(gravandoIndice, novoCmd);

      statusSistema = "LED AZUL ATIVO: Codigo copiado com sucesso para " + String(NOMES_BOTOES[gravandoIndice]);
      Serial.println(statusSistema);

      gravandoIndice = -1;
      mostrarLedAzulCopiado = true;
      tempoInicioLedAzul = millis();
      atualizarLEDsStatus(); // Acende o LED Azul (D6) por 3 segundos e depois o Verde (D7)
    }
    irrecv.resume();
  }

  // 2. Ciclo de leitura térmica e cálculo do Controlador PID a cada 2 segundos
  if (agora - tempoAnteriorCiclo >= intervaloCiclo) {
    double dt = (agora - tempoAnteriorCiclo) / 1000.0;
    tempoAnteriorCiclo = agora;

    sensoresTemp.requestTemperatures();
    float leitura = sensoresTemp.getTempCByIndex(0);

    if (leitura > -127.0) {
      temperaturaAtual = leitura;
      double erro = temperaturaAtual - SETPOINT_TEMP;

      if (modoAutomaticoPID) {
        integral += erro * dt;
        if (integral > 100.0) integral = 100.0;
        if (integral < 0.0)   integral = 0.0;

        double derivativa = (erro - erroAnterior) / dt;
        erroAnterior = erro;

        saidaPID = (Kp * erro) + (Ki * integral) + (Kd * derivativa);
        if (saidaPID > 100.0) saidaPID = 100.0;
        if (saidaPID < 0.0)   saidaPID = 0.0;

        if (temperaturaAtual >= SETPOINT_TEMP && saidaPID < 1.0) {
          saidaPID = 1.0;
        }

        if (agora - tempoUltimoDisparoPID >= 10000) {
          if (temperaturaAtual >= SETPOINT_TEMP && saidaPID > 0.0 && !arCondicionadoLigado && botoesGravados[0]) {
            emitirBotao(0, false); // Botão 01: Ligar
            tempoUltimoDisparoPID = agora;
          } else if (arCondicionadoLigado && saidaPID <= 0.0 && temperaturaAtual < (SETPOINT_TEMP - 1.0) && botoesGravados[1]) {
            emitirBotao(1, false); // Botão 02: Desligar
            tempoUltimoDisparoPID = agora;
          }
        }
      }
    }
  }
}
