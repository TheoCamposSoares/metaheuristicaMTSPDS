# Problema do Caixeiro Viajante Múltiplo com Estações de Drone (mTSP-DS)

Este repositório contém uma implementação modular em C++ desenvolvida para resolver o Problema do Caixeiro Viajante Múltiplo com Estações de Drones (mTSP-DS). O projeto conta com uma heurística construtiva inicial e meta-heurísticas de refinamento — **Iterated Local Search (ILS)** e **Simulated Annealing (SA)** — com o objetivo principal de otimizar e minimizar o *makespan* em diferentes configurações de instâncias.

## 📁 Estrutura do Repositório

```
mTSP-DS/
│
├── include/                        # Declarações e Cabeçalhos (.hpp)
│   ├── ils/                        
│   │   ├── ils.hpp                 # Declaração da lógica do ILS
│   │   └── mainILS.hpp             # Interface de execução do ILS
│   ├── simulatedAnnealing/   
│   │   ├── simulatedAnnealing.hpp  # Declaração da lógica do Simulated Annealing     
│   │   └── mainSA.hpp              # Interface de execução do Simulated Annealing
│   ├── entidades.hpp               # Definição das estruturas do problema 
│   ├── execUnica.hpp               # Interface para execução de uma instância
│   ├── heuristica.hpp              # Declaração da Heurística Construtiva
│   ├── leitorArquivos.hpp          # Declaração da leitura dos arquivos .mtspds
│   └── relatorio.hpp               # Declaração das funções de geração de relatórios e saída
│
├── instancias/                     # Conjunto de dados e instâncias de teste
│   ├── clustered/                  # Instâncias agrupadas
│   └── scattered/                  # Instâncias dispersas
│
├── resultados/                     # Relatórios e métricas de saída gerados
│   ├── ils/                        # Resultados e métricas do ILS
│   └── simAnnealing/               # Resultados e métricas do Simulated Annealing
│
├── src/                            # Implementação das lógicas em C++ (.cpp)
│   ├── heuristica/
│   │   └── heuristica.cpp          # Implementação da Heurística Construtiva
│   ├── ils/
│   │   ├── ils.cpp                 # Implementação do algoritmo Iterated Local Search
│   │   └── mainILS.cpp             # Rotina de execução e testes do ILS
│   ├── simulatedAnnealing/
│   │   ├── mainSA.cpp              # Rotina de execução e testes do Simulated Annealing
│   │   └── simulatedAnnealing.cpp  # Implementação do algoritmo Simulated Annealing
│   ├── execUnica.cpp               # Lógica para teste e depuração individual
│   ├── leitorArquivos.cpp          # Leitura dos dados das instâncias
│   ├── main.cpp                    # Ponto de entrada da aplicação
│   └── relatorio.cpp               # Geração e salvamento dos relatórios de execução
│
├── .gitignore
└── Makefile                        # Automação de compilação                 
```


## ▶️ Como Compilar e Executar

### Requisitos Mínimos
Compilador `g++` com suporte ao padrão C++17 ou superior.

### Compilando
Compile manualmente via terminal executando:

```bash
g++ -std=c++17 -Wall -Wextra -pedantic -Iinclude -Iinclude/simulatedAnnealing src/execUnica.cpp src/leitorArquivos.cpp src/main.cpp src/relatorio.cpp src/heuristica/heuristica.cpp src/ils/ils.cpp src/ils/mainILS.cpp src/simulatedAnnealing/mainSA.cpp src/simulatedAnnealing/simulatedAnnealing.cpp -o mtspds.exe
```

Ou, na pasta raiz do repositório, utilize o `Makefile` incluído para compilar o projeto:

- **Linux / macOS:** `make`
- **Windows:** `mingw32-make`

O `Makefile` compila os arquivos-objeto em `build/` e gera o executável **`mtspds`** (ou **`mtspds.exe`** no Windows) na raiz do projeto. Para limpar os arquivos gerados, utilize `make clean` (ou `mingw32-make clean`).

### Executando
Execute o programa a partir da pasta raiz do repositório, pois os caminhos de entrada e saída são relativos às pastas `instancias/` e `resultados/`.

- **Linux / macOS:** `./mtspds`
- **Windows:** `.\mtspds.exe`

Ao iniciar, selecione a meta-heurística:

1. **Iterated Local Search (ILS)**
2. **Simulated Annealing (SA)**

Em seguida, informe os parâmetros da execução:

1. O caminho da instância, por exemplo:
   - `instancias/clustered/B-n31-k5-r8.mtspds`
   - `instancias/scattered/A-n36-k5-r12.mtspds`
2. A velocidade dos drones, em uma das opções aceitas pelo programa: `0.5`, `1` ou `2`.
3. A quantidade de drones por estação: `1`, `2` ou `3`.

Exemplo de uma execução no Windows:

```text
Opcao: 1
Arquivo da instancia (ex.: instancias/clustered/B-n31-k5-r8.mtspds): instancias/clustered/B-n31-k5-r8.mtspds
Velocidade do drone (0.5, 1 ou 2): 0.5
Quantidade de drones por estacao (1, 2 ou 3): 2
```

O programa aplica a heurística construtiva e executa a meta-heurística selecionada. O ILS possui limite de busca de 60 segundos e usa semente fixa para a geração aleatória. O *makespan* inicial e final, a configuração utilizada e o número de iterações são exibidos no terminal.

Cada execução gera ou sobrescreve um relatório em formato texto, conforme o método escolhido:

| Meta-heurística | Arquivo gerado |
|---|---|
| ILS | `resultados/ils/<nome-da-instancia>_v<velocidade>_d<quantidade>.txt` |
| SA | `resultados/simAnnealing/<nome-da-instancia>_v<velocidade>_d<quantidade>.txt` |

Exemplo: executar a instância `B-n31-k5-r8.mtspds` com velocidade `0.5` e dois drones por estação gera `resultados/ils/B-n31-k5-r8_v0.5_d2.txt` para o ILS ou `resultados/simAnnealing/B-n31-k5-r8_v0.5_d2.txt` para o SA.