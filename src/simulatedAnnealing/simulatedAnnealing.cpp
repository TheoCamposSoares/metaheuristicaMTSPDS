#include "simulatedAnnealing.hpp"

#include "heuristica.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

using PosicoesNos = std::unordered_map<int, Coordenada>;

using EstacoesPorCliente = std::unordered_map<int, std::vector<int>>;

PosicoesNos indexarPosicoes(const Instancia& instancia) {
    PosicoesNos posicoes;
    posicoes.reserve(1 + instancia.clientes.size() + instancia.estacoes.size());
    posicoes.emplace(0, instancia.deposito.posicao);
    for (const Cliente& cliente : instancia.clientes) {
        posicoes.emplace(cliente.idCliente, cliente.posicao);
    }
    for (const EstacaoDrone& estacao : instancia.estacoes) {
        posicoes.emplace(-estacao.idEstacao, estacao.posicao);
    }
    return posicoes;
}

EstacoesPorCliente indexarEstacoesAlcancaveis(const Instancia& instancia) {
    EstacoesPorCliente estacoesPorCliente;
    for (const EstacaoDrone& estacao : instancia.estacoes) {
        for (int cliente : clientesNoAlcance(estacao, instancia.clientes)) {
            estacoesPorCliente[cliente].push_back(estacao.idEstacao);
        }
    }
    return estacoesPorCliente;
}

std::size_t sortearIndice(std::size_t quantidade, std::mt19937& gerador) {
    return std::uniform_int_distribution<std::size_t>(0, quantidade - 1)(gerador);
}

std::size_t sortearOutroIndice(
    std::size_t quantidade, std::size_t excluido, std::mt19937& gerador
) {
    const std::size_t indice = sortearIndice(quantidade - 1, gerador);
    return indice < excluido ? indice : indice + 1;
}

bool aplicarDoisOpt(Solucao& solucao, std::mt19937& gerador) {
    std::vector<RotaCaminhao*> rotasElegiveis;
    for (RotaCaminhao& rota : solucao.rotasCaminhoes) {
        if (rota.sequenciaNos.size() >= 4) {
            rotasElegiveis.push_back(&rota);
        }
    }
    if (rotasElegiveis.empty()) {
        return false;
    }

    auto& nos = rotasElegiveis[sortearIndice(rotasElegiveis.size(), gerador)]->sequenciaNos;
    const std::size_t internos = nos.size() - 2;
    std::size_t inicio = 1 + sortearIndice(internos, gerador);
    std::size_t fim = 1 + sortearOutroIndice(internos, inicio - 1, gerador);
    if (inicio > fim) {
        std::swap(inicio, fim);
    }
    std::reverse(nos.begin() + inicio, nos.begin() + fim + 1);
    return true;
}

bool aplicarRelocate(Solucao& solucao, std::mt19937& gerador) {
    auto& rotas = solucao.rotasCaminhoes;
    const std::size_t minimoInternos = rotas.size() > 1 ? 1 : 2;
    std::vector<std::size_t> origens;
    for (std::size_t i = 0; i < rotas.size(); ++i) {
        if (rotas[i].sequenciaNos.size() >= minimoInternos + 2) {
            origens.push_back(i);
        }
    }
    if (origens.empty()) {
        return false;
    }

    const std::size_t indiceOrigem = origens[sortearIndice(origens.size(), gerador)];
    auto& origem = rotas[indiceOrigem].sequenciaNos;
    const std::size_t posicaoOrigem = 1 + sortearIndice(origem.size() - 2, gerador);
    const int no = origem[posicaoOrigem];
    origem.erase(origem.begin() + posicaoOrigem);

    // Uma origem que ficou ociosa so oferece a posicao que desfaria o movimento.
    const std::size_t indiceDestino = origem.size() == 2
        ? sortearOutroIndice(rotas.size(), indiceOrigem, gerador)
        : sortearIndice(rotas.size(), gerador);
    auto& destino = rotas[indiceDestino].sequenciaNos;
    const std::size_t lacunas = destino.size() - 1;
    const std::size_t posicaoDestino = 1 + (indiceDestino == indiceOrigem
        ? sortearOutroIndice(lacunas, posicaoOrigem - 1, gerador)
        : sortearIndice(lacunas, gerador));
    destino.insert(destino.begin() + posicaoDestino, no);
    return true;
}

bool estacaoAtendeClientes(const Solucao& solucao, int estacao) {
    const auto& atendimentos = solucao.atendimentoDrones;
    return std::any_of(atendimentos.begin(), atendimentos.end(), [estacao](const auto& par) {
        return par.first == estacao;
    });
}

void removerVisitaSeEstacaoInativa(Solucao& solucao, int estacao) {
    if (estacaoAtendeClientes(solucao, estacao)) {
        return;
    }
    for (RotaCaminhao& rota : solucao.rotasCaminhoes) {
        auto& nos = rota.sequenciaNos;
        const auto visita = std::find(nos.begin(), nos.end(), -estacao);
        if (visita != nos.end()) {
            nos.erase(visita);
            return;
        }
    }
}

void inserirNoEmRota(Solucao& solucao, int no, std::mt19937& gerador) {
    auto& rotas = solucao.rotasCaminhoes;
    auto& nos = rotas[sortearIndice(rotas.size(), gerador)].sequenciaNos;
    const std::size_t posicao = 1 + sortearIndice(nos.size() - 1, gerador);
    nos.insert(nos.begin() + posicao, no);
}

bool aplicarReatribuicao(
    Solucao& solucao, const EstacoesPorCliente& estacoesPorCliente, std::mt19937& gerador
) {
    auto& atendimentos = solucao.atendimentoDrones;
    std::vector<std::size_t> elegiveis;
    for (std::size_t i = 0; i < atendimentos.size(); ++i) {
        if (estacoesPorCliente.at(atendimentos[i].second).size() > 1) {
            elegiveis.push_back(i);
        }
    }
    if (elegiveis.empty()) {
        return false;
    }

    auto& atribuicao = atendimentos[elegiveis[sortearIndice(elegiveis.size(), gerador)]];
    const int origem = atribuicao.first;
    const auto& estacoes = estacoesPorCliente.at(atribuicao.second);
    const auto indiceOrigem = std::find(estacoes.begin(), estacoes.end(), origem) - estacoes.begin();
    const int destino = estacoes[sortearOutroIndice(estacoes.size(), indiceOrigem, gerador)];
    const bool primeiraEntrega = !estacaoAtendeClientes(solucao, destino);
    atribuicao.first = destino;
    removerVisitaSeEstacaoInativa(solucao, origem);
    if (primeiraEntrega) {
        inserirNoEmRota(solucao, -destino, gerador);
    }
    return true;
}

bool transferirDroneParaCaminhao(Solucao& solucao, std::mt19937& gerador) {
    auto& atendimentos = solucao.atendimentoDrones;
    if (atendimentos.empty() || solucao.rotasCaminhoes.empty()) {
        return false;
    }

    const auto selecionado = atendimentos.begin() + sortearIndice(atendimentos.size(), gerador);
    const auto [estacao, cliente] = *selecionado;
    atendimentos.erase(selecionado);
    removerVisitaSeEstacaoInativa(solucao, estacao);
    inserirNoEmRota(solucao, cliente, gerador);
    return true;
}

bool transferirCaminhaoParaDrone(
    Solucao& solucao, const EstacoesPorCliente& estacoesPorCliente, std::mt19937& gerador
) {
    std::vector<std::pair<RotaCaminhao*, std::size_t>> elegiveis;
    for (RotaCaminhao& rota : solucao.rotasCaminhoes) {
        const auto& nos = rota.sequenciaNos;
        for (std::size_t i = 1; i + 1 < nos.size(); ++i) {
            if (nos[i] > 0 && estacoesPorCliente.count(nos[i]) != 0) {
                elegiveis.emplace_back(&rota, i);
            }
        }
    }
    if (elegiveis.empty()) {
        return false;
    }

    const auto [rota, posicao] = elegiveis[sortearIndice(elegiveis.size(), gerador)];
    auto& nos = rota->sequenciaNos;
    const int cliente = nos[posicao];
    const auto& estacoes = estacoesPorCliente.at(cliente);
    const int estacao = estacoes[sortearIndice(estacoes.size(), gerador)];
    const bool primeiraEntrega = !estacaoAtendeClientes(solucao, estacao);
    nos.erase(nos.begin() + posicao);
    solucao.atendimentoDrones.emplace_back(estacao, cliente);
    if (primeiraEntrega) {
        inserirNoEmRota(solucao, -estacao, gerador);
    }
    return true;
}

bool gerarVizinho(
    Solucao& candidata,
    const EstacoesPorCliente& estacoesPorCliente,
    std::mt19937& gerador
) {
    enum Movimento { DoisOpt, Relocate, Reatribuicao, TrocaModoAtendimento };
    std::array<Movimento, 4> movimentos{{DoisOpt, Relocate, Reatribuicao, TrocaModoAtendimento}};
    std::shuffle(movimentos.begin(), movimentos.end(), gerador);
    for (Movimento movimento : movimentos) {
        switch (movimento) {
        case DoisOpt:
            if (aplicarDoisOpt(candidata, gerador)) {
                return true;
            }
            break;
        case Relocate:
            if (aplicarRelocate(candidata, gerador)) {
                return true;
            }
            break;
        case Reatribuicao:
            if (aplicarReatribuicao(candidata, estacoesPorCliente, gerador)) {
                return true;
            }
            break;
        case TrocaModoAtendimento:
            if (sortearIndice(2, gerador) == 0) {
                if (transferirDroneParaCaminhao(candidata, gerador) ||
                    transferirCaminhaoParaDrone(candidata, estacoesPorCliente, gerador)) {
                    return true;
                }
            } else if (transferirCaminhaoParaDrone(candidata, estacoesPorCliente, gerador) ||
                       transferirDroneParaCaminhao(candidata, gerador)) {
                return true;
            }
            break;
        }
    }
    return false;
}

void recalcularMakespan(
    Solucao& solucao, const PosicoesNos& posicoes, int dronesPorEstacao, double alpha
) {
    std::unordered_map<int, std::vector<double>> voosPorEstacao;
    for (const auto& atribuicao : solucao.atendimentoDrones) {
        const double distancia = calcularDistancia(
            posicoes.at(-atribuicao.first), posicoes.at(atribuicao.second)
        );
        voosPorEstacao[atribuicao.first].push_back((2.0 * distancia) / alpha);
    }

    std::unordered_map<int, double> temposDrones;
    std::vector<double> cargas;
    for (auto& entrada : voosPorEstacao) {
        auto& voos = entrada.second;
        std::sort(voos.begin(), voos.end(), std::greater<double>());
        cargas.assign(std::min(voos.size(), static_cast<std::size_t>(dronesPorEstacao)), 0.0);
        for (double voo : voos) {
            *std::min_element(cargas.begin(), cargas.end()) += voo;
        }
        temposDrones.emplace(entrada.first, *std::max_element(cargas.begin(), cargas.end()));
    }

    solucao.makespan = 0.0;
    for (RotaCaminhao& rota : solucao.rotasCaminhoes) {
        rota.tempoViagem = 0.0;
        rota.estacoesVisitadas.clear();
        const auto& nos = rota.sequenciaNos;
        for (std::size_t i = 1; i < nos.size(); ++i) {
            rota.tempoViagem += calcularDistancia(posicoes.at(nos[i - 1]), posicoes.at(nos[i]));
            if (nos[i] < 0) {
                const int estacao = -nos[i];
                rota.estacoesVisitadas.push_back(estacao - 1);
                const double conclusao = rota.tempoViagem + temposDrones.at(estacao);
                solucao.makespan = std::max(solucao.makespan, conclusao);
            }
        }
        solucao.makespan = std::max(solucao.makespan, rota.tempoViagem);
    }
    if (!std::isfinite(solucao.makespan)) {
        throw std::invalid_argument("O makespan deve ser finito.");
    }
}

double calibrarTemperatura(
    const Solucao& inicial,
    const PosicoesNos& posicoes,
    const EstacoesPorCliente& estacoesPorCliente,
    int dronesPorEstacao,
    double alpha,
    const ParametrosSA& parametros,
    std::mt19937& gerador
) {
    double mediaPositiva = 0.0;
    std::size_t pioras = 0;
    for (std::size_t i = 0; i < parametros.amostrasTemperatura; ++i) {
        Solucao candidata = inicial;
        if (!gerarVizinho(candidata, estacoesPorCliente, gerador)) {
            break;
        }
        recalcularMakespan(candidata, posicoes, dronesPorEstacao, alpha);
        const double delta = candidata.makespan - inicial.makespan;
        if (delta > 0.0) {
            ++pioras;
            mediaPositiva += (delta - mediaPositiva) / pioras;
        }
    }
    if (pioras == 0) {
        const double fallback = 0.05 * inicial.makespan;
        return fallback > 0.0 ? fallback : 0.05;
    }
    return -mediaPositiva / std::log(parametros.probabilidadeAceitacaoInicial);
}

bool entreZeroEUm(double valor) {
    return valor > 0.0 && valor < 1.0;
}

}  // namespace

void avaliarSolucaoSimulatedAnnealing(const Instancia& instancia, Solucao& solucao,
                                      int dronesPorEstacao, double alpha) {
    if (dronesPorEstacao <= 0 || !std::isfinite(alpha) || alpha <= 0.0) {
        throw std::invalid_argument("A quantidade de drones e alpha devem ser positivos e finitos.");
    }
    recalcularMakespan(solucao, indexarPosicoes(instancia), dronesPorEstacao, alpha);
}

Solucao executarSimulatedAnnealing(
    const Instancia& instancia,
    const Solucao& solucaoInicial,
    int dronesPorEstacao,
    double alpha,
    const ParametrosSA& parametros
) {
    EstatisticasSA estatisticas;
    return executarSimulatedAnnealing(
        instancia, solucaoInicial, dronesPorEstacao, alpha, parametros, estatisticas
    );
}

Solucao executarSimulatedAnnealing(
    const Instancia& instancia,
    const Solucao& solucaoInicial,
    int dronesPorEstacao,
    double alpha,
    const ParametrosSA& parametros,
    EstatisticasSA& estatisticas
) {
    estatisticas = {};
    if (dronesPorEstacao <= 0 || !std::isfinite(alpha) || alpha <= 0.0) {
        throw std::invalid_argument("A quantidade de drones e alpha devem ser positivos e finitos.");
    }
    if (!entreZeroEUm(parametros.taxaResfriamento) ||
        !entreZeroEUm(parametros.probabilidadeAceitacaoInicial) ||
        !entreZeroEUm(parametros.temperaturaFinalRelativa) ||
        parametros.amostrasTemperatura == 0 || parametros.iteracoesPorNo == 0) {
        throw std::invalid_argument("Parametros do Simulated Annealing invalidos.");
    }

    const PosicoesNos posicoes = indexarPosicoes(instancia);
    const EstacoesPorCliente estacoesPorCliente = indexarEstacoesAlcancaveis(instancia);
    std::mt19937 gerador(parametros.seed);
    Solucao atual = solucaoInicial;
    recalcularMakespan(atual, posicoes, dronesPorEstacao, alpha);
    Solucao melhor = atual;

    const double temperaturaInicial = calibrarTemperatura(
        atual, posicoes, estacoesPorCliente, dronesPorEstacao, alpha, parametros, gerador
    );
    if (!std::isfinite(temperaturaInicial)) {
        throw std::invalid_argument("A temperatura inicial deve ser finita.");
    }

    // O numero de nos internos inicial fixa o tamanho de cada nivel de temperatura.
    std::size_t totalNos = 0;
    for (const RotaCaminhao& rota : atual.rotasCaminhoes) {
        totalNos += rota.sequenciaNos.size() - 2;
    }
    if (totalNos > std::numeric_limits<std::size_t>::max() / parametros.iteracoesPorNo) {
        throw std::invalid_argument("A quantidade de iteracoes por temperatura excede o limite.");
    }
    const std::size_t iteracoes = std::max<std::size_t>(100, parametros.iteracoesPorNo * totalNos);
    const double temperaturaFinal = temperaturaInicial * parametros.temperaturaFinalRelativa;
    std::uniform_real_distribution<double> uniforme(0.0, 1.0);
    double temperatura = temperaturaInicial;

    while (temperatura > temperaturaFinal) {
        for (std::size_t i = 0; i < iteracoes; ++i) {
            Solucao candidata = atual;
            if (!gerarVizinho(candidata, estacoesPorCliente, gerador)) {
                return melhor;
            }
            recalcularMakespan(candidata, posicoes, dronesPorEstacao, alpha);
            ++estatisticas.iteracoes;
            const double delta = candidata.makespan - atual.makespan;
            if (delta <= 0.0 || uniforme(gerador) < std::exp(-delta / temperatura)) {
                ++estatisticas.movimentosAceitos;
                atual = std::move(candidata);
                if (atual.makespan < melhor.makespan) {
                    melhor = atual;
                }
            }
        }
        const double proximaTemperatura = temperatura * parametros.taxaResfriamento;
        if (proximaTemperatura >= temperatura) {
            break;
        }
        temperatura = proximaTemperatura;
    }
    return melhor;
}
