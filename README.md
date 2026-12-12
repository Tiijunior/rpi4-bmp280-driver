# Device Driver I²C para o sensor BMP280 — Raspberry Pi 4

Driver para o kernel Linux 6.1 que lê pressão e temperatura do sensor **BMP280** pelo barramento I²C do Raspberry Pi 4 e calcula a **altitude barométrica**.

Este repositório acompanha o artigo:

> **Desenvolvimento de um device driver I²C para o sensor BMP280 na Raspberry Pi 4 aplicado à altimetria barométrica**
> Yago José Barros Caetano e Tiago Norberto de Andrade Junior — Faculdade de Tecnologia SENAI Anchieta, São Paulo, 2026.

## O que o driver faz

- Registra um `i2c_driver` e cria o dispositivo de caractere `/dev/bmp280`.
- No `probe`, confere o ID do chip (`0x58`), faz o reset e lê os 24 bytes de calibração gravados na fábrica.
- A cada leitura, dispara uma medição em modo *forced* (pressão x16, temperatura x2) e aplica a compensação do datasheet da Bosch usando apenas inteiros (o kernel não usa ponto flutuante).
- Calcula a altitude pela atmosfera padrão (ISA), com ajuste do altímetro (QNH) configurável em tempo de execução.

Exemplo de saída:

```text
$ cat /dev/bmp280
T=25.08 C P=1013.25 hPa A=12 m
```

## Arquivos

| Arquivo | Função |
|---|---|
| `bmp280_driver.c` | Código-fonte do driver |
| `bmp280-overlay.dts` | Device Tree overlay que declara o sensor no barramento I2C1 |
| `Makefile` | Compilação do módulo (`bmp280_driver.ko`) |

## Hardware

| BMP280 | Raspberry Pi 4 (pino físico) |
|---|---|
| VCC / VIN | 1 (3,3 V) |
| GND | 6 (GND) |
| SDA | 3 (GPIO2) |
| SCL | 5 (GPIO3) |
| SDO | GND → endereço `0x76` (no 3,3 V → `0x77`) |
| CSB | 3,3 V (seleciona a interface I²C) |

- Use **3,3 V**. Os GPIOs do Raspberry Pi operam em 3,3 V.
- Segundo o datasheet, o CSB deve ficar ligado ao VDDIO para selecionar o I²C, e o SDO não pode ficar flutuante.
- Para usar o endereço `0x77`, troque `0x76` por `0x77` no `.dts` (na propriedade `reg` e no nome do nó).

## Requisitos

- Raspberry Pi 4 com Raspberry Pi OS 64 bits
- Kernel **6.1.21-v8+**
- Pacotes:

```bash
sudo apt update
sudo apt install raspberrypi-kernel-headers build-essential device-tree-compiler i2c-tools
```

## Compilação e uso

```bash
sudo i2cdetect -y 1                   # deve mostrar o endereço 76
make
dtc -@ -I dts -O dtb -o bmp280.dtbo bmp280-overlay.dts
sudo cp bmp280.dtbo /boot/overlays/   # em sistemas novos: /boot/firmware/overlays/
sudo insmod bmp280_driver.ko
sudo dtoverlay bmp280                 # o probe roda neste momento
dmesg | tail
cat /dev/bmp280
```

O driver só executa o `probe` quando o overlay cria o nó `compatible = "tna,bmp280"` no Device Tree. Por isso a ordem entre `insmod` e `dtoverlay` não importa.

Para remover:

```bash
sudo dtoverlay -r bmp280
sudo rmmod bmp280_driver
```

### Ajuste do altímetro (QNH)

A altitude depende da pressão de referência ao nível do mar. Informe o valor da sua região, em Pa:

```bash
echo 101800 | sudo tee /sys/module/bmp280_driver/parameters/qnh_pa
```

O padrão é `101325` Pa (atmosfera padrão).

## Relação com o artigo

| Tema do artigo | Onde aparece no código |
|---|---|
| Sensor de pressão absoluta, modos *sleep*, *forced* e *normal* (seção 2.2) | Medição em modo *forced*: escrita em `CTRL_MEAS` (`0xF4`) e leitura de `0xF7` a `0xFC` |
| Parâmetros de compensação gravados na fábrica (seção 2.2) | `bmp280_load_calib()` e `struct bmp280_calib` |
| Endereço I²C `0x76`/`0x77` e ligação de CSB/SDO (seção 2.2) | `bmp280-overlay.dts` e tabela de ligação acima |
| Protocolo I²C: endereço, leitura/escrita e confirmação (seção 2.3) | `bmp280_read_regs()` e `bmp280_write_reg()` |
| `i2c_driver`, `i2c_client`, `i2c_set_clientdata()`/`i2c_get_clientdata()` (seção 2.4) | `struct i2c_driver bmp280_driver`, `probe` e `remove` |
| `probe_new`, `remove` e `module_i2c_driver()` do Linux 6.1 (seção 2.4) | Declaração do `i2c_driver` no fim do arquivo |
| `i2c_transfer()` com mensagens combinadas (seção 2.4) | Leitura de registradores com 2 mensagens (escrita do endereço + leitura) |
| Pressão local x pressão ajustada, atmosfera padrão (seção 2.6) | `bmp280_altitude()` e parâmetro `qnh_pa` |

Sobre o subsistema IIO (seção 2.5): o artigo o apresenta como a infraestrutura do kernel para sensores de pressão e temperatura. Este driver expõe os dados por dispositivo de caractere, e não por IIO. O kernel já inclui um driver IIO para o BMP280, e por isso o overlay usa o `compatible` próprio `tna,bmp280`, para os dois não disputarem o mesmo sensor.

## Como funciona

1. **Leitura de registradores:** `i2c_transfer()` com duas mensagens, uma escrevendo o endereço do registrador e outra lendo os bytes.
2. **Compensação:** as fórmulas inteiras de 32 e 64 bits do datasheet convertem os valores brutos (20 bits) em temperatura (centésimos de °C) e pressão (Pa, formato Q24.8).
3. **Altitude:** a pressão é normalizada pelo QNH (`p × 101325 / QNH`) e interpolada linearmente em uma tabela da atmosfera padrão, com nós a cada 250 m de −500 m a 5000 m. O erro da interpolação fica abaixo de 1 m.
4. **Concorrência:** um `mutex` protege cada medição.

### Validação

A compensação foi conferida com os coeficientes de calibração e os valores brutos de exemplo do datasheet da Bosch, resultando em 25,08 °C e cerca de 100653 Pa.

## Limitações

- A altitude só é confiável quando o QNH está ajustado. Como discutido no artigo, a pressão local e a pressão reduzida ao nível do mar são grandezas distintas, e diferenças entre a atmosfera real e a padrão geram divergências entre altitude indicada e altitude verdadeira.
- A tabela ISA cobre de −500 m a 5000 m. Fora dessa faixa, a altitude é limitada aos extremos.
- O driver aceita apenas o BMP280 (ID `0x58`). O BME280 (ID `0x60`) é recusado.
- Projeto didático: não substitui um altímetro certificado.

## Compatibilidade de kernel

O código foi escrito para o kernel **6.1**. Em kernels mais novos, estas APIs mudam:

| API | Kernel 6.1 (este código) | Kernel mais novo |
|---|---|---|
| `class_create` | `class_create(THIS_MODULE, nome)` | `class_create(nome)` (a partir do 6.4) |
| `devnode` da classe | `char *f(struct device *dev, umode_t *mode)` | `const struct device *dev` (a partir do 6.2) |
| `probe` I²C | `.probe_new` | `.probe` com 1 argumento (a partir do 6.6) |

## Solução de problemas

- **`i2cdetect` não mostra `76`:** confira SDA/SCL, a alimentação e o SDO. Se mostrar `77`, ajuste o endereço no `.dts`.
- **`/dev/bmp280` não aparece:** confira `sudo dtoverlay -l` e `dmesg | tail`.
- **`chip id 0x60` no `dmesg`:** o módulo é um BME280, não um BMP280.
- **`insmod: File exists`:** o módulo já está carregado (`lsmod | grep bmp280`).
- **Altitude estranha:** ajuste o `qnh_pa` com a pressão ao nível do mar da sua região.

## Referências

- BOSCH SENSORTEC. *BMP280: digital pressure sensor — data sheet*. Rev. 1.26, out. 2021.
- NXP SEMICONDUCTORS. *I²C-bus specification and user manual (UM10204)*. Rev. 7.0, out. 2021.
- THE KERNEL DEVELOPMENT COMMUNITY. *Implementing I2C device drivers*. Linux 6.1. <https://docs.kernel.org/6.1/i2c/writing-clients.html>
- THE KERNEL DEVELOPMENT COMMUNITY. *Industrial I/O — Introduction*. Linux 6.1. <https://docs.kernel.org/6.1/driver-api/iio/intro.html>
- MOCHEL, Patrick. *The Linux Kernel Device Model*. Linux 6.1. <https://docs.kernel.org/6.1/driver-api/driver-model/overview.html>
- NATIONAL WEATHER SERVICE. *Pressure definitions*. <https://www.weather.gov/bou/pressure_definitions>
- FEDERAL AVIATION ADMINISTRATION. *Barometric altimeter errors and setting procedures*. <https://www.faa.gov/air_traffic/publications/aim_html/chap7_section_2.html>
- RASPBERRY PI. *Raspberry Pi computer hardware*. <https://www.raspberrypi.com/documentation/computers/raspberry-pi.html>

## Autores

- Yago José Barros Caetano
- Tiago Norberto de Andrade Junior

## Licença

Código sob licença **GPL-2.0** (`SPDX-License-Identifier: GPL-2.0` e `MODULE_LICENSE("GPL")`). Adicione um arquivo `LICENSE` ao repositório.
