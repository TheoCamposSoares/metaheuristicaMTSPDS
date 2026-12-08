#include "../../include/ils/ils.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <utility>

namespace {
constexpr double EPSILON = 1e-9;
}

ILS::ILS(const Instancia& instancia, double fatorVelocidadeDrone, int dronesPorEstacao, int seed)
    : instancia_(instancia),
      fatorVelocidadeDrone_(fatorVelocidadeDrone),
      dronesPorEstacao_(dronesPorEstacao),
      geradorAleatorio_(seed) {
    numClientes_ = static_cast<int>(instancia_.clientes.size());
    numEstacoes_ = static_cast<int>(instancia_.estacoes.size());
    numCaminhoes_ = instancia_.deposito.qntCaminhoes;

    std::vector<Coordenada> coordenadas;
    coordenadas.push_back(instancia_.deposito.posicao);
    for (const auto& cliente : instancia_.clientes) coordenadas.push_back(cliente.posicao);
    for (const auto& estacao : instancia_.estacoes) coordenadas.push_back(estacao.posicao);

    const int totalNos = static_cast<int>(coordenadas.size());
    matrizDistancias_.assign(totalNos, std::vector<double>(totalNos, 0.0));
    for (int i = 0; i < totalNos; ++i) {
        for (int j = 0; j < totalNos; ++j) {
            double dx = coordenadas[i].x - coordenadas[j].x;
            double dy = coordenadas[i].y - coordenadas[j].y;
            matrizDistancias_[i][j] = std::sqrt(dx * dx + dy * dy);
        }
    }

    estacoesNoAlcance_.assign(numClientes_, {});
    for (int c = 0; c < numClientes_; ++c) {
        for (int e = 0; e < numEstacoes_; ++e) {
            if (matrizDistancias_[c + 1][numClientes_ + e + 1] <= instancia_.raio) {
                estacoesNoAlcance_[c].push_back(e);
            }
        }
    }
}

int ILS::obterIndiceMatriz(int no) const {
    if (no > 0) return no;
    if (no < 0) return numClientes_ - no;
    return 0;
}

bool ILS::tempoEsgotado() const {
    std::chrono::duration<double> decorrido = std::chrono::steady_clock::now() - tempoInicio_;
    return decorrido.count() > limiteTempoSegundos_;
}

int ILS::sortearInteiro(int limiteExclusivo) {
    return static_cast<int>(geradorAleatorio_() % static_cast<unsigned>(limiteExclusivo));
}

double ILS::sortearProbabilidade() {
    return std::uniform_real_distribution<double>(0.0, 1.0)(geradorAleatorio_);
}

bool ILS::isSolucaoMelhor(double makespan1, double soma1, double makespan2, double soma2) {
    if (makespan1 < makespan2 - EPSILON) return true;
    if (makespan1 > makespan2 + EPSILON) return false;
    return soma1 < soma2 - EPSILON;
}

// Funções de Avaliação
void ILS::calcularMetricasRota(const std::vector<int>& rota,
                               const std::vector<double>& tempoOperacaoEstacao,
                               double& tempoConclusao, double& custoSecundario) const {
    double tempoCaminhao = 0.0;
    double maiorConclusaoEstacao = 0.0;
    double somaConclusoesEstacoes = 0.0;
    int noAnterior = 0;

    for (int noAtual : rota) {
        tempoCaminhao += distanciaEntreNos(noAnterior, noAtual);
        noAnterior = noAtual;
        if (noAtual < 0) {
            int idxEstacao = -noAtual - 1;
            double conclusaoEstacao = tempoCaminhao + tempoOperacaoEstacao[idxEstacao];
            maiorConclusaoEstacao = std::max(maiorConclusaoEstacao, conclusaoEstacao);
            somaConclusoesEstacoes += conclusaoEstacao;
        }
    }
    tempoCaminhao += distanciaEntreNos(noAnterior, 0);
    tempoConclusao = std::max(tempoCaminhao, maiorConclusaoEstacao);
    custoSecundario = tempoCaminhao + somaConclusoesEstacoes;
}

void ILS::calcularTemposEstacoes(SolucaoInterna& sol) const {
    std::vector<std::vector<double>> temposVoosPorEstacao(numEstacoes_);
    for (int c = 0; c < numClientes_; ++c) {
        int estacao = sol.atendimentoCliente[c];
        if (estacao >= 0) {
            double tempoIdaVolta = 2.0 * distanciaEntreNos(c + 1, -(estacao + 1)) / fatorVelocidadeDrone_;
            temposVoosPorEstacao[estacao].push_back(tempoIdaVolta);
        }
    }

    sol.tempoOperacaoEstacao.assign(numEstacoes_, 0.0);
    for (int e = 0; e < numEstacoes_; ++e) {
        if (temposVoosPorEstacao[e].empty()) continue;
        std::sort(temposVoosPorEstacao[e].begin(), temposVoosPorEstacao[e].end(), std::greater<double>());
        std::vector<double> cargaDrones(dronesPorEstacao_, 0.0);
        for (double tempoVoo : temposVoosPorEstacao[e]) {
            *std::min_element(cargaDrones.begin(), cargaDrones.end()) += tempoVoo;
        }
        sol.tempoOperacaoEstacao[e] = *std::max_element(cargaDrones.begin(), cargaDrones.end());
    }
}

void ILS::atualizarObjetivoGlobal(SolucaoInterna& sol) const {
    sol.makespan = 0.0;
    sol.somaCustosSecundarios = 0.0;
    for (int r = 0; r < numCaminhoes_; ++r) {
        sol.makespan = std::max(sol.makespan, sol.tempoConclusaoRota[r]);
        sol.somaCustosSecundarios += sol.custoSecundarioRota[r];
    }
}

void ILS::recomputarTodasRotas(SolucaoInterna& sol) const {
    sol.tempoConclusaoRota.assign(numCaminhoes_, 0.0);
    sol.custoSecundarioRota.assign(numCaminhoes_, 0.0);
    for (int r = 0; r < numCaminhoes_; ++r) {
        calcularMetricasRota(sol.rotas[r], sol.tempoOperacaoEstacao,
                             sol.tempoConclusaoRota[r], sol.custoSecundarioRota[r]);
    }
    atualizarObjetivoGlobal(sol);
}

void ILS::normalizarSolucao(SolucaoInterna& sol) const {
    calcularTemposEstacoes(sol);

    std::vector<int> clientesPorEstacao(numEstacoes_, 0);
    for (int c = 0; c < numClientes_; ++c) {
        if (sol.atendimentoCliente[c] >= 0) clientesPorEstacao[sol.atendimentoCliente[c]]++;
    }

    for (auto& rota : sol.rotas) {
        rota.erase(std::remove_if(rota.begin(), rota.end(),
                                  [&](int no) { return no < 0 && clientesPorEstacao[-no - 1] == 0; }),
                   rota.end());
    }

    recomputarTodasRotas(sol);

    std::vector<char> estacaoPresenteNaRota(numEstacoes_, 0);
    for (const auto& rota : sol.rotas) {
        for (int no : rota) {
            if (no < 0) estacaoPresenteNaRota[-no - 1] = 1;
        }
    }

    for (int e = 0; e < numEstacoes_; ++e) {
        if (clientesPorEstacao[e] > 0 && !estacaoPresenteNaRota[e]) {
            inserirNaMelhorPosicao(sol, -(e + 1));
        }
    }
}

// Funções de Conversão e Inserção
ILS::SolucaoInterna ILS::converterParaInterna(const Solucao& solucaoExterna) const {
    SolucaoInterna sol;
    sol.rotas.assign(numCaminhoes_, {});
    for (int r = 0; r < static_cast<int>(solucaoExterna.rotasCaminhoes.size()) && r < numCaminhoes_; ++r) {
        for (int no : solucaoExterna.rotasCaminhoes[r].sequenciaNos) {
            if (no != 0) sol.rotas[r].push_back(no);
        }
    }

    sol.atendimentoCliente.assign(numClientes_, -1);
    for (const auto& atendimento : solucaoExterna.atendimentoDrones) {
        sol.atendimentoCliente[atendimento.second - 1] = atendimento.first - 1;
    }

    calcularTemposEstacoes(sol);
    recomputarTodasRotas(sol);
    return sol;
}

Solucao ILS::converterParaSaida(const SolucaoInterna& sol) const {
    Solucao saida;
    for (int r = 0; r < numCaminhoes_; ++r) {
        if (sol.rotas[r].empty()) continue;
        RotaCaminhao rotaCaminhao;
        rotaCaminhao.id = static_cast<int>(saida.rotasCaminhoes.size()) + 1;
        rotaCaminhao.sequenciaNos = sol.rotas[r];
        double distanciaTotal = 0.0;
        int noAnterior = 0;
        for (int noAtual : sol.rotas[r]) {
            distanciaTotal += distanciaEntreNos(noAnterior, noAtual);
            noAnterior = noAtual;
            if (noAtual < 0) rotaCaminhao.estacoesVisitadas.push_back(-noAtual - 1);
        }
        distanciaTotal += distanciaEntreNos(noAnterior, 0);
        rotaCaminhao.tempoViagem = distanciaTotal;
        saida.rotasCaminhoes.push_back(rotaCaminhao);
    }
    for (int c = 0; c < numClientes_; ++c) {
        if (sol.atendimentoCliente[c] >= 0) {
            saida.atendimentoDrones.push_back({sol.atendimentoCliente[c], c + 1});
        }
    }
    saida.makespan = sol.makespan;
    return saida;
}

void ILS::inserirNaMelhorPosicao(SolucaoInterna& sol, int no) const {
    double melhorMakespan = std::numeric_limits<double>::max();
    double melhorSoma = melhorMakespan;
    int melhorRota = 0;
    int melhorPosicao = 0;

    for (int r = 0; r < numCaminhoes_; ++r) {
        double maxOutrasRotas = 0.0;
        double somaOutrasRotas = 0.0;
        for (int q = 0; q < numCaminhoes_; ++q) {
            if (q != r) {
                maxOutrasRotas = std::max(maxOutrasRotas, sol.tempoConclusaoRota[q]);
                somaOutrasRotas += sol.custoSecundarioRota[q];
            }
        }
        auto& rota = sol.rotas[r];
        for (int pos = 0; pos <= static_cast<int>(rota.size()); ++pos) {
            rota.insert(rota.begin() + pos, no);
            double conclusaoRota, secundarioRota;
            calcularMetricasRota(rota, sol.tempoOperacaoEstacao, conclusaoRota, secundarioRota);
            rota.erase(rota.begin() + pos);

            double novoMakespan = std::max(maxOutrasRotas, conclusaoRota);
            double novaSoma = somaOutrasRotas + secundarioRota;
            if (isSolucaoMelhor(novoMakespan, novaSoma, melhorMakespan, melhorSoma)) {
                melhorMakespan = novoMakespan;
                melhorSoma = novaSoma;
                melhorRota = r;
                melhorPosicao = pos;
            }
        }
    }
    sol.rotas[melhorRota].insert(sol.rotas[melhorRota].begin() + melhorPosicao, no);
    calcularMetricasRota(sol.rotas[melhorRota], sol.tempoOperacaoEstacao,
                         sol.tempoConclusaoRota[melhorRota], sol.custoSecundarioRota[melhorRota]);
    atualizarObjetivoGlobal(sol);
}

void ILS::inserirEmPosicaoAleatoria(SolucaoInterna& sol, int no) {
    int r = sortearInteiro(numCaminhoes_);
    int pos = sortearInteiro(static_cast<int>(sol.rotas[r].size()) + 1);
    sol.rotas[r].insert(sol.rotas[r].begin() + pos, no);
}

void ILS::removerClienteDasRotas(SolucaoInterna& sol, int indiceCliente) const {
    for (auto& rota : sol.rotas) {
        auto it = std::find(rota.begin(), rota.end(), indiceCliente + 1);
        if (it != rota.end()) {
            rota.erase(it);
            return;
        }
    }
}

// Busca Local
bool ILS::avaliarEAplicarMovimento(SolucaoInterna& sol,
                                   int idxRota1, const std::vector<int>& novaRota1,
                                   int idxRota2, const std::vector<int>& novaRota2) const {
    double conclusao1, secundario1;
    double conclusao2 = 0.0, secundario2 = 0.0;
    calcularMetricasRota(novaRota1, sol.tempoOperacaoEstacao, conclusao1, secundario1);
    if (idxRota2 >= 0) {
        calcularMetricasRota(novaRota2, sol.tempoOperacaoEstacao, conclusao2, secundario2);
    }

    double maxOutrasRotas = 0.0;
    double somaOutrasRotas = 0.0;
    for (int q = 0; q < numCaminhoes_; ++q) {
        if (q != idxRota1 && q != idxRota2) {
            maxOutrasRotas = std::max(maxOutrasRotas, sol.tempoConclusaoRota[q]);
            somaOutrasRotas += sol.custoSecundarioRota[q];
        }
    }
    double novoMakespan = std::max({maxOutrasRotas, conclusao1, conclusao2});
    double novaSoma = somaOutrasRotas + secundario1 + secundario2;

    if (!isSolucaoMelhor(novoMakespan, novaSoma, sol.makespan, sol.somaCustosSecundarios)) {
        return false;
    }

    sol.rotas[idxRota1] = novaRota1;
    sol.tempoConclusaoRota[idxRota1] = conclusao1;
    sol.custoSecundarioRota[idxRota1] = secundario1;
    if (idxRota2 >= 0) {
        sol.rotas[idxRota2] = novaRota2;
        sol.tempoConclusaoRota[idxRota2] = conclusao2;
        sol.custoSecundarioRota[idxRota2] = secundario2;
    }
    sol.makespan = novoMakespan;
    sol.somaCustosSecundarios = novaSoma;
    return true;
}

bool ILS::buscaLocalRelocar(SolucaoInterna& sol) const {
    const std::vector<int> rotaVazia;
    for (int r1 = 0; r1 < numCaminhoes_; ++r1) {
        for (int i = 0; i < static_cast<int>(sol.rotas[r1].size()); ++i) {
            int noMovido = sol.rotas[r1][i];
            std::vector<int> rotaOrigemSemNo = sol.rotas[r1];
            rotaOrigemSemNo.erase(rotaOrigemSemNo.begin() + i);

            for (int r2 = 0; r2 < numCaminhoes_; ++r2) {
                if (r2 == r1) {
                    for (int j = 0; j <= static_cast<int>(rotaOrigemSemNo.size()); ++j) {
                        if (j == i) continue;
                        std::vector<int> rotaModificada = rotaOrigemSemNo;
                        rotaModificada.insert(rotaModificada.begin() + j, noMovido);
                        if (avaliarEAplicarMovimento(sol, r1, rotaModificada, -1, rotaVazia)) return true;
                    }
                } else {
                    for (int j = 0; j <= static_cast<int>(sol.rotas[r2].size()); ++j) {
                        std::vector<int> rotaDestinoComNo = sol.rotas[r2];
                        rotaDestinoComNo.insert(rotaDestinoComNo.begin() + j, noMovido);
                        if (avaliarEAplicarMovimento(sol, r1, rotaOrigemSemNo, r2, rotaDestinoComNo)) return true;
                    }
                }
            }
        }
    }
    return false;
}

bool ILS::buscaLocalTrocar(SolucaoInterna& sol) const {
    const std::vector<int> rotaVazia;
    for (int r1 = 0; r1 < numCaminhoes_; ++r1) {
        for (int i = 0; i < static_cast<int>(sol.rotas[r1].size()); ++i) {
            for (int r2 = r1; r2 < numCaminhoes_; ++r2) {
                for (int j = (r1 == r2 ? i + 1 : 0); j < static_cast<int>(sol.rotas[r2].size()); ++j) {
                    if (r1 == r2) {
                        std::vector<int> rotaModificada = sol.rotas[r1];
                        std::swap(rotaModificada[i], rotaModificada[j]);
                        if (avaliarEAplicarMovimento(sol, r1, rotaModificada, -1, rotaVazia)) return true;
                    } else {
                        std::vector<int> novaRota1 = sol.rotas[r1];
                        std::vector<int> novaRota2 = sol.rotas[r2];
                        std::swap(novaRota1[i], novaRota2[j]);
                        if (avaliarEAplicarMovimento(sol, r1, novaRota1, r2, novaRota2)) return true;
                    }
                }
            }
        }
    }
    return false;
}

bool ILS::buscaLocal2Opt(SolucaoInterna& sol) const {
    const std::vector<int> rotaVazia;
    for (int r = 0; r < numCaminhoes_; ++r) {
        for (int i = 0; i + 1 < static_cast<int>(sol.rotas[r].size()); ++i) {
            for (int j = i + 1; j < static_cast<int>(sol.rotas[r].size()); ++j) {
                std::vector<int> rotaInvertida = sol.rotas[r];
                std::reverse(rotaInvertida.begin() + i, rotaInvertida.begin() + j + 1);
                if (avaliarEAplicarMovimento(sol, r, rotaInvertida, -1, rotaVazia)) return true;
            }
        }
    }
    return false;
}

bool ILS::buscaLocalModoAtendimento(SolucaoInterna& sol) const {
    for (int c = 0; c < numClientes_; ++c) {
        std::vector<int> opcoesAtendimento;
        if (sol.atendimentoCliente[c] != -1) opcoesAtendimento.push_back(-1);
        for (int estacao : estacoesNoAlcance_[c]) {
            if (estacao != sol.atendimentoCliente[c]) opcoesAtendimento.push_back(estacao);
        }

        for (int novoModo : opcoesAtendimento) {
            SolucaoInterna candidata = sol;
            if (candidata.atendimentoCliente[c] == -1) removerClienteDasRotas(candidata, c);
            candidata.atendimentoCliente[c] = novoModo;
            normalizarSolucao(candidata);
            if (novoModo == -1) inserirNaMelhorPosicao(candidata, c + 1);

            if (isSolucaoMelhor(candidata.makespan, candidata.somaCustosSecundarios,
                                sol.makespan, sol.somaCustosSecundarios)) {
                sol = std::move(candidata);
                return true;
            }
        }
    }
    return false;
}

void ILS::executarBuscaLocal(SolucaoInterna& sol) const {
    bool houveMelhora = true;
    while (houveMelhora && !tempoEsgotado()) {
        houveMelhora = buscaLocalModoAtendimento(sol) ||
                       buscaLocalRelocar(sol) ||
                       buscaLocalTrocar(sol) ||
                       buscaLocal2Opt(sol);
    }
}

// Perturbação
ILS::SolucaoInterna ILS::perturbarSolucao(const SolucaoInterna& sol, int intensidade) {
    SolucaoInterna perturbada = sol;
    for (int passo = 0; passo < intensidade; ++passo) {
        int c = sortearInteiro(numClientes_);
        const auto& estacoesValidas = estacoesNoAlcance_[c];
        bool atendidoPorCaminhao = perturbada.atendimentoCliente[c] < 0;
        if (atendidoPorCaminhao) removerClienteDasRotas(perturbada, c);

        int novoAtendimento;
        if (estacoesValidas.empty()) {
            novoAtendimento = -1;
        } else if (atendidoPorCaminhao) {
            novoAtendimento = (sortearProbabilidade() < 0.5)
                                  ? estacoesValidas[sortearInteiro(static_cast<int>(estacoesValidas.size()))]
                                  : -1;
        } else {
            novoAtendimento = (sortearProbabilidade() < 0.5)
                                  ? -1
                                  : estacoesValidas[sortearInteiro(static_cast<int>(estacoesValidas.size()))];
        }

        perturbada.atendimentoCliente[c] = novoAtendimento;
        if (novoAtendimento < 0) inserirEmPosicaoAleatoria(perturbada, c + 1);
    }
    normalizarSolucao(perturbada);
    return perturbada;
}

// ILS
Solucao ILS::resolver(const Solucao& solucaoInicial, double limiteSegundos) {
    tempoInicio_ = std::chrono::steady_clock::now();
    limiteTempoSegundos_ = limiteSegundos;
    iteracoes_ = 0;

    SolucaoInterna solucaoAtual = converterParaInterna(solucaoInicial);
    if (std::fabs(solucaoAtual.makespan - solucaoInicial.makespan) > 1e-6) {
        std::cerr << "AVISO: makespan recalculado (" << solucaoAtual.makespan
                  << ") difere do da heuristica (" << solucaoInicial.makespan << ").\n";
    }

    executarBuscaLocal(solucaoAtual);
    SolucaoInterna melhorSolucao = solucaoAtual;

    const int limiteIteracoesSemMelhora = 150;
    const double toleranciaAceite = 1.02;
    const int intensidadeMaxima = std::max(2, numClientes_ / 5);
    int iteracoesSemMelhora = 0;

    while (!tempoEsgotado()) {
        ++iteracoes_;
        int intensidadeAtual = std::min(2 + iteracoesSemMelhora / 20, intensidadeMaxima);

        SolucaoInterna candidata = perturbarSolucao(solucaoAtual, intensidadeAtual);
        executarBuscaLocal(candidata);

        if (isSolucaoMelhor(candidata.makespan, candidata.somaCustosSecundarios,
                            melhorSolucao.makespan, melhorSolucao.somaCustosSecundarios)) {
            melhorSolucao = candidata;
            iteracoesSemMelhora = 0;
        } else {
            ++iteracoesSemMelhora;
        }

        if (isSolucaoMelhor(candidata.makespan, candidata.somaCustosSecundarios,
                            solucaoAtual.makespan, solucaoAtual.somaCustosSecundarios) ||
            candidata.makespan <= solucaoAtual.makespan * toleranciaAceite) {
            solucaoAtual = std::move(candidata);
        }

        if (iteracoesSemMelhora >= limiteIteracoesSemMelhora) {
            solucaoAtual = melhorSolucao;
            iteracoesSemMelhora = 0;
        }
    }
    return converterParaSaida(melhorSolucao);
}