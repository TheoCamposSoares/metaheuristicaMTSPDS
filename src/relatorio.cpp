#include "../include/relatorio.hpp"
#include "../include/leitorArquivos.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

bool salvarDetalhesExecUnica(const std::string& caminhoArquivoInstancia,
                             const Instancia& instancia,
                             const Solucao& solucao,
                             double velocidadeDrone,
                             int dronesPorEstacao,
                             const std::string& pastaSaida,
                             double upperBoundInicial,
                             bool timeoutAtingido,
                             bool metodoMetaHeuristico) {

    // Extrai o nome do arquivo
    std::size_t posUltimaBarra = caminhoArquivoInstancia.find_last_of("/\\");
    std::string nomeArquivo = (posUltimaBarra == std::string::npos)
                                  ? caminhoArquivoInstancia
                                  : caminhoArquivoInstancia.substr(posUltimaBarra + 1);

    std::size_t posExt = nomeArquivo.find_last_of('.');
    std::string nomeBase = (posExt == std::string::npos) ? nomeArquivo : nomeArquivo.substr(0, posExt);

    // Monta o caminho final do arquivo
    std::ostringstream oss;
    if(metodoMetaHeuristico){
        oss << pastaSaida << "/" << "simAnnealing/"<< nomeBase << "_v" << std::fixed << std::setprecision(1)
            << velocidadeDrone << "_d" << dronesPorEstacao << ".txt";
    } else {
        oss << pastaSaida << "/" << "ils/"<< nomeBase << "_v" << std::fixed << std::setprecision(1)
            << velocidadeDrone << "_d" << dronesPorEstacao << ".txt";
    }

    std::string caminhoFinal = oss.str();

    std::ofstream arquivo(caminhoFinal);
    if (!arquivo.is_open()) {
        std::cerr << "ERRO: Nao foi possivel criar o arquivo em: " << caminhoFinal
                  << " (Verifique se a pasta '" << pastaSaida << "' existe!)\n";
        return false;
    }

    arquivo << std::fixed << std::setprecision(2);

    // Informacoes da instancia
    arquivo << "=== Informacoes da instancia ===\n";
    arquivo << "Arquivo: " << caminhoArquivoInstancia << "\n";
    arquivo << "Deposito: (" << instancia.deposito.posicao.x << ", " << instancia.deposito.posicao.y << ")\n";
    arquivo << "Clientes: " << instancia.clientes.size() << "\n";
    arquivo << "Estacoes: " << instancia.estacoes.size() << "\n";
    arquivo << "Caminhoes: " << instancia.deposito.qntCaminhoes << "\n";
    arquivo << "Alcance das estacoes: " << instancia.raio << "\n";
    arquivo << "Velocidade do drone: " << velocidadeDrone << "\n";
    arquivo << "Drones por estacao: " << dronesPorEstacao << "\n\n";

    // Clientes ao alcance de cada estacao
    arquivo << "=== Clientes ao alcance de cada estacao ===\n";
    for (std::size_t i = 0; i < instancia.estacoes.size(); ++i) {
        arquivo << "Estacao " << (i + 1) << ":";
        bool primeiro = true;
        for (const auto& cli : instancia.clientes) {
            double dx = instancia.estacoes[i].posicao.x - cli.posicao.x;
            double dy = instancia.estacoes[i].posicao.y - cli.posicao.y;
            double dist = std::sqrt(dx * dx + dy * dy);
            if (dist <= instancia.raio) {
                if (!primeiro) arquivo << ",";
                arquivo << " " << cli.idCliente;
                primeiro = false;
            }
        }
        arquivo << "\n";
    }
    arquivo << "\n";

    // Atribuicoes dos drones: <estacao 0-based, cliente 1-based>
    arquivo << "=== Atribuicoes dos drones ===\n";
    for (const auto& droneAtend : solucao.atendimentoDrones) {
        arquivo << "Estacao " << (droneAtend.first + 1) << " -> Cliente " << droneAtend.second << "\n";
    }
    arquivo << "\n";

    // Soma dos tempos de voo por estacao
    arquivo << "=== Soma dos tempos de voo por estacao ===\n";
    std::vector<double> tempoEstacoes(instancia.estacoes.size(), 0.0);
    for (const auto& droneAtend : solucao.atendimentoDrones) {
        int idEstacao = droneAtend.first;
        int idCliente = droneAtend.second;

        if (idEstacao < 0 || idEstacao >= (int)instancia.estacoes.size()) continue;

        auto itCli = std::find_if(instancia.clientes.begin(), instancia.clientes.end(),
                                  [idCliente](const Cliente& c) { return c.idCliente == idCliente; });

        if (itCli != instancia.clientes.end()) {
            double dx = instancia.estacoes[idEstacao].posicao.x - itCli->posicao.x;
            double dy = instancia.estacoes[idEstacao].posicao.y - itCli->posicao.y;
            double dist = std::sqrt(dx * dx + dy * dy);
            tempoEstacoes[idEstacao] += (2.0 * dist) / velocidadeDrone;
        }
    }

    for (std::size_t i = 0; i < instancia.estacoes.size(); ++i) {
        arquivo << "Estacao " << (i + 1) << ": " << tempoEstacoes[i] << "\n";
    }
    arquivo << "\n";

    // Rotas dos caminhoes
    arquivo << "=== Rotas dos caminhoes ===\n";
    arquivo << "No 0 representa o deposito, nos positivos representam clientes e nos negativos representam estacoes (por exemplo, -1 e a estacao 1).\n";
    for (const auto& rota : solucao.rotasCaminhoes) {
        std::vector<int> nos;
        for (int no : rota.sequenciaNos)
            if (no != 0) nos.push_back(no);

        if (nos.empty()) continue;   // caminhao que nao sai do deposito

        arquivo << "Caminhao " << rota.id << ": 0";
        for (int no : nos) {
            arquivo << " -> " << no;
        }
        arquivo << " -> 0 | distancia: " << rota.tempoViagem << "\n";
    }
    arquivo << "\n";

    // Resultado
    if (upperBoundInicial >= 0.0) {
        arquivo << "Makespan inicial (heuristica): " << upperBoundInicial << "\n";
    }
    arquivo << "Makespan final: " << solucao.makespan << "\n";
    if (upperBoundInicial > 0.0) {
        double melhora = (upperBoundInicial - solucao.makespan) / upperBoundInicial * 100.0;
        arquivo << "Melhora sobre a heuristica: " << melhora << "%\n";
    }
    arquivo << "\n";

    if (timeoutAtingido) {
        arquivo << "Limite de tempo atingido: busca interrompida, "
                   "a solucao nao tem garantia de otimalidade.\n";
    }

    arquivo.close();
    std::cout << "Relatorio salvo com sucesso em '" << caminhoFinal << "'\n";
    return true;
}