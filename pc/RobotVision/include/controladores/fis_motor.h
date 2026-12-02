#pragma once
// =============================================================================
// controladores/fis_motor.h  —  Lector y evaluador de archivos .fis de MATLAB
// =============================================================================
// Motor de inferencia del difuso MAMDANI (ley 2, ley_mamdani.h). Permite que el
// carro ejecute EXACTAMENTE el FIS disenado en el Fuzzy Logic Designer: se
// exporta con Export > To File y se copia a 1_ejecutar con el nombre
// espcar_mamdani.fis. Si el archivo no esta, se usa la copia embebida
// (DEFAULT_MAMDANI_FIS, abajo), que es el espcar_mamdani.fis del 19/11/2026.
//
// Soporta lo que usa evalfis para un Mamdani tipo 1:
//   pertenencias: trimf, trapmf, gaussmf, gauss2mf, gbellmf, pimf, smf, zmf, sigmf
//   AndMethod min|prod, OrMethod max|probor, ImpMethod min|prod,
//   AggMethod max|sum|probor,
//   DefuzzMethod centroid|bisector|mom|lom|som
//   reglas con pesos, conexion AND/OR, indice 0 (no importa) y negativos (NOT)
// Igual que evalfis: entradas saturadas al rango, salida discretizada en 101
// puntos del rango, y si ninguna regla dispara la salida es el centro del rango.
//
// Optimizacion (resultados identicos bit a bit a la version anterior):
//   - el tipo de cada pertenencia y los metodos (and/or/imp/agg/defuzz) se
//     convierten a un codigo numerico al leer el archivo, en vez de comparar
//     cadenas en cada punto;
//   - las pertenencias de SALIDA en los 101 puntos no dependen de la entrada:
//     se calculan una sola vez al leer el archivo (tabla), en vez de 25 reglas
//     x 101 puntos x exp() en cada foto.
// =============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <locale>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace fis {

// ─── Funciones de pertenencia (mismas formulas que MATLAB) ──────────────────
inline float trimf(float x, float a, float b, float c) {
    const float l = b > a ? (x - a) / (b - a) : (x >= b ? 1.0f : 0.0f);
    const float r = c > b ? (c - x) / (c - b) : (x <= b ? 1.0f : 0.0f);
    return std::max(std::min(l, r), 0.0f);
}
inline float trapmf(float x, float a, float b, float c, float d) {
    const float l = b > a ? (x - a) / (b - a) : (x >= a ? 1.0f : 0.0f);
    const float r = d > c ? (d - x) / (d - c) : (x <= d ? 1.0f : 0.0f);
    return std::max(std::min(std::min(l, 1.0f), r), 0.0f);
}
inline float gaussmf(float x, float sigma, float c) {
    if (sigma <= 0.0f) return x == c ? 1.0f : 0.0f;
    const float z = (x - c) / sigma;
    return std::exp(-0.5f * z * z);
}
inline float smf(float x, float a, float b) {          // subida en S
    if (a >= b) return x >= 0.5f * (a + b) ? 1.0f : 0.0f;
    if (x <= a) return 0.0f;
    if (x >= b) return 1.0f;
    if (x <= 0.5f * (a + b)) { const float t = (x - a) / (b - a); return 2.0f * t * t; }
    const float t = (x - b) / (b - a);
    return 1.0f - 2.0f * t * t;
}
inline float zmf(float x, float a, float b) {          // bajada en Z
    if (a >= b) return x <= 0.5f * (a + b) ? 1.0f : 0.0f;
    if (x <= a) return 1.0f;
    if (x >= b) return 0.0f;
    if (x <= 0.5f * (a + b)) { const float t = (x - a) / (b - a); return 1.0f - 2.0f * t * t; }
    const float t = (x - b) / (b - a);
    return 2.0f * t * t;
}
inline float pimf(float x, float a, float b, float c, float d) {   // campana Pi = S * Z
    return smf(x, a, b) * zmf(x, c, d);
}

// Codigo numerico del tipo de pertenencia (se fija al leer el .fis)
enum class MfKind : int { Unknown, Tri, Trap, Gauss, Gauss2, Gbell, Pi, S, Z, Sig };

inline MfKind mf_kind(const std::string& type) {
    if (type == "trimf")    return MfKind::Tri;
    if (type == "trapmf")   return MfKind::Trap;
    if (type == "gaussmf")  return MfKind::Gauss;
    if (type == "gauss2mf") return MfKind::Gauss2;
    if (type == "gbellmf")  return MfKind::Gbell;
    if (type == "pimf")     return MfKind::Pi;
    if (type == "smf")      return MfKind::S;
    if (type == "zmf")      return MfKind::Z;
    if (type == "sigmf")    return MfKind::Sig;
    return MfKind::Unknown;
}

struct MembershipFunction {
    std::string name, type;
    std::vector<float> p;
    MfKind kind = MfKind::Unknown;   // se llena con prepare() / parse()

    void prepare() { kind = mf_kind(type); }

    float eval(float x) const {
        auto P = [&](std::size_t i) { return i < p.size() ? p[i] : 0.0f; };
        // Si nadie llamo prepare(), se deduce del texto (misma salida).
        const MfKind k = kind != MfKind::Unknown ? kind : mf_kind(type);
        switch (k) {
            case MfKind::Tri:   return trimf(x, P(0), P(1), P(2));
            case MfKind::Trap:  return trapmf(x, P(0), P(1), P(2), P(3));
            case MfKind::Gauss: return gaussmf(x, P(0), P(1));
            case MfKind::Gauss2: {
                const float l = x <= P(1) ? gaussmf(x, P(0), P(1)) : 1.0f;
                const float r = x >= P(3) ? gaussmf(x, P(2), P(3)) : 1.0f;
                return l * r;
            }
            case MfKind::Gbell: {
                const float a = P(0) == 0.0f ? 1e-9f : P(0);
                return 1.0f / (1.0f + std::pow(std::fabs((x - P(2)) / a), 2.0f * P(1)));
            }
            case MfKind::Pi:  return pimf(x, P(0), P(1), P(2), P(3));
            case MfKind::S:   return smf(x, P(0), P(1));
            case MfKind::Z:   return zmf(x, P(0), P(1));
            case MfKind::Sig: return 1.0f / (1.0f + std::exp(-P(0) * (x - P(1))));
            default:          return 0.0f;
        }
    }
};

struct Variable {
    std::string name;
    float lo = -1.0f, hi = 1.0f;
    std::vector<MembershipFunction> mfs;
};

struct Rule {
    std::vector<int> antecedent;   // indice 1..n, 0 = no importa, negativo = NOT
    int consequent = 0;            // indice 1..n de la salida (negativo = NOT)
    float weight = 1.0f;
    int connection = 1;            // 1 AND, 2 OR
};

// Metodo de desdifusion: 0 = el del archivo, 1 centroid, 2 lom, 3 mom, 4 som, 5 bisector
enum class Defuzz : int { File = 0, Centroid = 1, Lom = 2, Mom = 3, Som = 4, Bisector = 5 };

inline Defuzz defuzz_from_name(const std::string& m) {
    if (m == "centroid") return Defuzz::Centroid;
    if (m == "lom")      return Defuzz::Lom;
    if (m == "som")      return Defuzz::Som;
    if (m == "bisector") return Defuzz::Bisector;
    return Defuzz::Mom;   // cualquier otro texto se trataba como mom
}

// Numero de puntos de la salida (como evalfis)
inline constexpr int OUTPUT_POINTS = 101;

struct Fis {
    std::string name;
    std::string and_method = "min", or_method = "max", imp_method = "min",
                agg_method = "max", defuzz_method = "centroid";
    std::vector<Variable> inputs;
    Variable output;
    std::vector<Rule> rules;

    // ── Datos precalculados (prepare()) ──
    bool prepared = false;
    bool and_prod = false, or_probor = false, imp_prod = false;
    int agg = 0;                        // 0 max, 1 sum, 2 probor
    Defuzz defuzz = Defuzz::Centroid;   // el del archivo
    std::array<float, OUTPUT_POINTS> y{};                    // puntos de la salida
    std::vector<std::array<float, OUTPUT_POINTS>> out_mu;    // pertenencia de cada MF de salida

    // Convierte los textos a codigos y llena las tablas. Lo llama parse().
    void prepare() {
        for (auto& v : inputs) for (auto& m : v.mfs) m.prepare();
        for (auto& m : output.mfs) m.prepare();
        and_prod = and_method == "prod";
        or_probor = or_method == "probor";
        imp_prod = imp_method == "prod";
        agg = agg_method == "sum" ? 1 : agg_method == "probor" ? 2 : 0;
        defuzz = defuzz_from_name(defuzz_method);
        const float lo = output.lo, hi = output.hi;
        for (int n = 0; n < OUTPUT_POINTS; ++n)
            y[n] = lo + (hi - lo) * static_cast<float>(n) / (OUTPUT_POINTS - 1);
        out_mu.assign(output.mfs.size(), {});
        for (std::size_t m = 0; m < output.mfs.size(); ++m)
            for (int n = 0; n < OUTPUT_POINTS; ++n) out_mu[m][n] = output.mfs[m].eval(y[n]);
        prepared = true;
    }
};

// ─── Lectura del formato de texto .fis ──────────────────────────────────────
namespace detail {
inline std::string trim(const std::string& s) {
    const auto a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    return s.substr(a, s.find_last_not_of(" \t\r\n") - a + 1);
}
inline std::string unquote(std::string s) {
    s = trim(s);
    if (s.size() >= 2 && s.front() == '\'' && s.back() == '\'') s = s.substr(1, s.size() - 2);
    return s;
}
inline std::vector<float> numbers(const std::string& s) {
    std::vector<float> v;
    std::string t = s;
    for (char& c : t) if (c == '[' || c == ']' || c == ',' || c == ':' || c == '(' || c == ')') c = ' ';
    std::istringstream in(t);
    in.imbue(std::locale::classic());
    double x;
    while (in >> x) v.push_back(static_cast<float>(x));
    return v;
}
} // namespace detail

// Devuelve false y un mensaje si el texto no es un Mamdani de 2 entradas y 1 salida.
inline bool parse(const std::string& text, Fis& out, std::string& error) {
    using namespace detail;
    Fis f;
    std::istringstream in(text);
    std::string line, section;
    Variable* var = nullptr;
    int num_inputs = 0, num_outputs = 0;
    std::string type;
    while (std::getline(in, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '%') continue;
        if (line.front() == '[') {
            section = line;
            if (section.rfind("[Input", 0) == 0) { f.inputs.emplace_back(); var = &f.inputs.back(); }
            else if (section.rfind("[Output", 0) == 0) { var = &f.output; }
            else var = nullptr;
            continue;
        }
        if (section == "[Rules]") {
            // "4 1, 1 (1) : 1"  ->  antecedentes, consecuente (peso) : conexion
            const auto comma = line.find(',');
            const auto paren = line.find('(');
            const auto colon = line.find(':', paren == std::string::npos ? 0 : paren);
            if (comma == std::string::npos || paren == std::string::npos || colon == std::string::npos) {
                error = "regla mal escrita: " + line; return false;
            }
            Rule r;
            for (float v : numbers(line.substr(0, comma))) r.antecedent.push_back(static_cast<int>(v));
            const auto cons = numbers(line.substr(comma + 1, paren - comma - 1));
            const auto w = numbers(line.substr(paren, colon - paren));
            const auto conn = numbers(line.substr(colon + 1));
            if (cons.empty()) { error = "regla sin consecuente: " + line; return false; }
            r.consequent = static_cast<int>(cons[0]);
            r.weight = w.empty() ? 1.0f : w[0];
            r.connection = conn.empty() ? 1 : static_cast<int>(conn[0]);
            f.rules.push_back(r);
            continue;
        }
        const auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string key = trim(line.substr(0, eq));
        const std::string val = trim(line.substr(eq + 1));
        if (section == "[System]") {
            if (key == "Name") f.name = unquote(val);
            else if (key == "Type") type = unquote(val);
            else if (key == "NumInputs") num_inputs = std::atoi(val.c_str());
            else if (key == "NumOutputs") num_outputs = std::atoi(val.c_str());
            else if (key == "AndMethod") f.and_method = unquote(val);
            else if (key == "OrMethod") f.or_method = unquote(val);
            else if (key == "ImpMethod") f.imp_method = unquote(val);
            else if (key == "AggMethod") f.agg_method = unquote(val);
            else if (key == "DefuzzMethod") f.defuzz_method = unquote(val);
        } else if (var) {
            if (key == "Name") var->name = unquote(val);
            else if (key == "Range") {
                const auto r = numbers(val);
                if (r.size() == 2) { var->lo = r[0]; var->hi = r[1]; }
            } else if (key.rfind("MF", 0) == 0 && key != "NumMFs") {
                // MF1='Zero':'pimf',[-0.45 -0.05 0.05 0.45]
                const auto q1 = val.find('\'');
                const auto q2 = val.find('\'', q1 + 1);
                const auto q3 = val.find('\'', q2 + 1);
                const auto q4 = val.find('\'', q3 + 1);
                if (q4 == std::string::npos) { error = "MF mal escrita: " + line; return false; }
                MembershipFunction mf;
                mf.name = val.substr(q1 + 1, q2 - q1 - 1);
                mf.type = val.substr(q3 + 1, q4 - q3 - 1);
                mf.p = numbers(val.substr(q4 + 1));
                const int idx = std::atoi(key.c_str() + 2);
                if (idx < 1) { error = "indice de MF invalido: " + line; return false; }
                if (static_cast<int>(var->mfs.size()) < idx) var->mfs.resize(static_cast<std::size_t>(idx));
                var->mfs[static_cast<std::size_t>(idx - 1)] = mf;
            }
        }
    }
    if (type != "mamdani") { error = "el .fis no es tipo mamdani"; return false; }
    if (num_inputs != 2 || f.inputs.size() != 2 || num_outputs != 1) {
        error = "el carro espera 2 entradas (error, deltae) y 1 salida"; return false;
    }
    if (f.rules.empty() || f.output.mfs.empty()) { error = "el .fis no tiene reglas o salida"; return false; }
    for (const auto& r : f.rules) {
        if (r.antecedent.size() != 2) { error = "regla con un numero de entradas distinto de 2"; return false; }
        for (std::size_t k = 0; k < 2; ++k)
            if (std::abs(r.antecedent[k]) > static_cast<int>(f.inputs[k].mfs.size())) {
                error = "regla con una MF que no existe"; return false;
            }
        if (r.consequent == 0 || std::abs(r.consequent) > static_cast<int>(f.output.mfs.size())) {
            error = "regla con una salida que no existe"; return false;
        }
    }
    f.prepare();
    out = std::move(f);
    error.clear();
    return true;
}

// ─── Evaluacion (como evalfis, 101 puntos de salida) ────────────────────────
// method: Defuzz::File usa el metodo del archivo.
inline float evaluate(const Fis& fin, float x1, float x2, Defuzz method) {
    // Un Fis armado a mano (sin parse) se prepara en una copia: mismo resultado.
    Fis tmp;
    const Fis* fp = &fin;
    if (!fin.prepared) { tmp = fin; tmp.prepare(); fp = &tmp; }
    const Fis& f = *fp;

    const float in[2] = {
        std::clamp(std::isfinite(x1) ? x1 : 0.0f, f.inputs[0].lo, f.inputs[0].hi),
        std::clamp(std::isfinite(x2) ? x2 : 0.0f, f.inputs[1].lo, f.inputs[1].hi)};
    constexpr int N = OUTPUT_POINTS;
    const auto& y = f.y;
    float agg[N] = {};
    for (const auto& r : f.rules) {
        // Grado de cada antecedente
        float deg[2];
        int used = 0;
        for (std::size_t k = 0; k < 2; ++k) {
            const int idx = r.antecedent[k];
            if (idx == 0) { deg[k] = -1.0f; continue; }               // no importa
            float m = f.inputs[k].mfs[static_cast<std::size_t>(std::abs(idx) - 1)].eval(in[k]);
            if (idx < 0) m = 1.0f - m;                                // NOT
            deg[k] = m;
            ++used;
        }
        if (used == 0) continue;
        float w;
        if (r.connection == 1) {                                      // AND
            w = 1.0f;
            for (float d : deg) if (d >= 0.0f) w = f.and_prod ? w * d : std::min(w, d);
        } else {                                                       // OR
            w = 0.0f;
            for (float d : deg) if (d >= 0.0f) w = f.or_probor ? w + d - w * d : std::max(w, d);
        }
        w *= r.weight;
        if (w <= 0.0f) continue;
        const auto& mu = f.out_mu[static_cast<std::size_t>(std::abs(r.consequent) - 1)];
        const bool negate = r.consequent < 0;
        for (int n = 0; n < N; ++n) {
            float m = mu[n];
            if (negate) m = 1.0f - m;
            const float clipped = f.imp_prod ? w * m : std::min(w, m);  // implicacion
            if (f.agg == 1)      agg[n] += clipped;
            else if (f.agg == 2) agg[n] = agg[n] + clipped - agg[n] * clipped;
            else                 agg[n] = std::max(agg[n], clipped);
        }
    }
    const Defuzz dm = method == Defuzz::File ? f.defuzz : method;
    float total = 0.0f, peak = 0.0f;
    for (int n = 0; n < N; ++n) { total += agg[n]; peak = std::max(peak, agg[n]); }
    const float lo = f.output.lo, hi = f.output.hi;
    if (total <= 0.0f) return 0.5f * (lo + hi);                       // ninguna regla disparo
    if (dm == Defuzz::Centroid) {
        float s = 0.0f;
        for (int n = 0; n < N; ++n) s += agg[n] * y[n];
        return s / total;
    }
    if (dm == Defuzz::Bisector) {
        float acc = 0.0f;
        for (int n = 0; n < N; ++n) { acc += agg[n]; if (acc >= 0.5f * total) return y[n]; }
        return y[N - 1];
    }
    // mom, lom, som: puntos donde la agregacion es maxima (igualdad exacta, como MATLAB)
    int first = -1, last = -1;
    float sum = 0.0f;
    int count = 0;
    for (int n = 0; n < N; ++n) {
        if (agg[n] == peak) {
            if (first < 0) first = n;
            last = n;
            sum += y[n];
            ++count;
        }
    }
    if (dm == Defuzz::Som) return y[first];
    if (dm == Defuzz::Lom) return y[last];
    return sum / static_cast<float>(count);                           // mom
}

// Version anterior con el metodo por nombre ("" = el del archivo).
inline float evaluate(const Fis& f, float x1, float x2, const std::string& defuzz_override = "") {
    return evaluate(f, x1, x2,
                    defuzz_override.empty() ? Defuzz::File : defuzz_from_name(defuzz_override));
}

// ─── FIS embebido: espcar_mamdani.fis (19/11/2026) ──────────────────────────
inline const char* DEFAULT_MAMDANI_FIS = R"FIS([System]
Name='espcar_mamdani'
Type='mamdani'
Version=2.0
NumInputs=2
NumOutputs=1
NumRules=25
AndMethod='min'
OrMethod='max'
ImpMethod='min'
AggMethod='max'
DefuzzMethod='lom'

[Input1]
Name='error'
Range=[-1 1]
NumMFs=5
MF1='Zero':'pimf',[-0.45 -0.05 0.05 0.45]
MF2='PM':'gaussmf',[0.2123 0.5]
MF3='NM':'gaussmf',[0.2123 -0.5]
MF4='NG':'pimf',[-2.569 -1.672 -1.098 0.0005732]
MF5='PG':'pimf',[0.53 0.77 2 2]

[Input2]
Name='deltae'
Range=[-1 1]
NumMFs=5
MF1='NG':'pimf',[-2 -2 -0.725 -0.224657534246575]
MF2='NM':'trimf',[-1 -0.5 0.171689497716895]
MF3='zero':'trimf',[-0.5 0 0.5]
MF4='PM':'trimf',[-0.0511415525114156 0.5 1]
MF5='PG':'pimf',[0.51324200913242 0.725 2 2]

[Output1]
Name='output1'
Range=[-1 1]
NumMFs=5
MF1='NG':'gaussmf',[0.308974738944961 -0.93]
MF2='NM':'gaussmf',[0.185764905177151 -0.465296803652968]
MF3='zero':'gaussmf',[0.110140361315889 2.776e-17]
MF4='PM':'gaussmf',[0.210585268290591 0.5]
MF5='PG':'gaussmf',[0.318282375112501 0.93]

[Rules]
4 1, 1 (1) : 1
4 2, 1 (1) : 1
4 3, 1 (1) : 1
4 4, 2 (1) : 1
4 5, 3 (1) : 1
3 1, 1 (1) : 1
3 2, 1 (1) : 1
3 3, 2 (1) : 1
3 4, 3 (1) : 1
3 5, 4 (1) : 1
1 1, 1 (1) : 1
1 2, 2 (1) : 1
1 3, 3 (1) : 1
1 4, 4 (1) : 1
1 5, 5 (1) : 1
2 1, 2 (1) : 1
2 2, 3 (1) : 1
2 3, 4 (1) : 1
2 4, 5 (1) : 1
2 5, 5 (1) : 1
5 1, 3 (1) : 1
5 2, 4 (1) : 1
5 3, 5 (1) : 1
5 4, 5 (1) : 1
5 5, 5 (1) : 1
)FIS";

// FIS activo del Mamdani. Se fija una vez al arrancar (antes de los hilos);
// despues solo se lee.
inline std::shared_ptr<const Fis>& active_storage() {
    static std::shared_ptr<const Fis> active;
    return active;
}
inline const Fis& active() {
    auto& a = active_storage();
    if (!a) {
        Fis f;
        std::string err;
        parse(DEFAULT_MAMDANI_FIS, f, err);
        a = std::make_shared<const Fis>(std::move(f));
    }
    return *a;
}
inline void set_active(const Fis& f) {
    Fis copy = f;
    if (!copy.prepared) copy.prepare();
    active_storage() = std::make_shared<const Fis>(std::move(copy));
}

} // namespace fis
