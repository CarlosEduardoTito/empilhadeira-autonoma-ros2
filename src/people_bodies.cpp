// Pessoas andando no atacarejo (gerado no mundo por scripts/gen_people.py).
//
// 1. Anda com os actors (walk.dae) pelas rotas do SDF do plugin, em vez do <script> fixo do Gazebo: acelera e
//    freia, vira enquanto anda (curva suave, so gira parada em meia-volta) e para nas pausas da rota.
// 2. <ceder>true</ceder>: a pessoa para se a empilhadeira (contorno real, pose do simulador) estiver no caminho
//    a frente dela; se esperar mais de <espera_max> s, da meia-volta. Com false ela segue a rota sem olhar o robo
//    (pior caso, usado na avaliacao da camada de seguranca).
// 3. Move <actor>_corpo (pernas + tronco so com colisao, "collide_without_contact": o lidar ve, mas nao empurra
//    nada) para a pose da pessoa -- os lidars do tipo "ray" nao enxergam actors.
//
// SDF:
//   <plugin name="people_bodies" filename="libpeople_bodies.so">
//     <robo>forklift</robo> <ceder>true</ceder> <espera_max>8</espera_max>
//     <pessoa nome="pessoa_1" v="1.1">x0 y0 pausa0  x1 y1 pausa1 ...</pessoa>   (ida e volta, em laco)
//   </plugin>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace gazebo
{
namespace
{
constexpr double kDt = 0.02;          // s: periodo de atualizacao (50 Hz de tempo simulado)
constexpr double kAcc = 1.2;          // m/s2 para acelerar
constexpr double kDec = 2.0;          // m/s2 para frear
constexpr double kTurn = 2.6;         // rad/s: giro maximo do corpo
constexpr double kAnimWalk = 5.1;     // walk.dae: avanco da animacao por metro andado (exemplo do Gazebo)
constexpr double kArrive = 0.05;      // m: chegou ao ponto da rota
// contorno da empilhadeira no frame do modelo (base_footprint = eixo dianteiro): corpo + garfos/palete
constexpr double kRobBack = -1.30, kRobFront = 1.60, kRobHalf = 0.505;
constexpr double kMargin = 0.35;      // raio da pessoa + folga que ela mantem
const double kProbe[] = {0.3, 0.6, 0.9, 1.2};   // m a frente da pessoa conferidos contra o contorno
constexpr double kLane = 2.5;         // m: faixa do robo a frente/atras do contorno em que a pessoa atrapalha
constexpr double kAtrapalha = 2.0;    // s atrapalhando um robo parado antes de sair da frente
constexpr double kLado = 0.45;        // m alem do contorno+folga para onde ela se afasta de lado
constexpr double kLadoMax = 20.0;     // s: se o robo continua ali, volta a rota mesmo assim (se livre)
// circulo varrido pelo robo girando no lugar em torno do eixo: frente com palete (1.60, 0.505) -> 1.68 m.
// A faixa (kLane) nao cobre quem esta ao lado da frente: a pessoa ficava dentro do giro, a seguranca parava o
// giro e os dois esperavam (caso visto: ~2 min parado na aproximacao do pallet_6).
constexpr double kGiro = 1.68;
constexpr double kGiroFora = kGiro + kMargin + 0.20;   // m do eixo para onde ela sai, pela propria rota

double Wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

struct Pessoa
{
  std::string nome;
  double v_nom = 1.1;
  std::vector<ignition::math::Vector3d> pts;   // x, y, pausa
  physics::ActorPtr actor;
  physics::ModelPtr corpo;
  physics::TrajectoryInfoPtr traj;
  bool tem_parada = false;
  int idx = 1, dir = 1;
  double x = 0, y = 0, yaw = 0, v = 0, pausa = 0, espera = 0;
  // passo para o lado quando atrapalha o robo parado
  bool desvio = false;
  double ax = 0, ay = 0, atrapalha = 0, no_lado = 0;
  double rx0 = 0, ry0 = 0;   // onde estava o eixo do robo quando ela saiu da frente
};
}  // namespace

class PeopleBodies : public WorldPlugin
{
public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;
    if (sdf->HasElement("robo")) {robo_nome_ = sdf->Get<std::string>("robo");}
    if (sdf->HasElement("ceder")) {ceder_ = sdf->Get<bool>("ceder");}
    if (sdf->HasElement("espera_max")) {espera_max_ = sdf->Get<double>("espera_max");}
    if (sdf->HasElement("altura")) {altura_ = sdf->Get<double>("altura");}
    for (auto e = sdf->HasElement("pessoa") ? sdf->GetElement("pessoa") : nullptr; e;
      e = e->GetNextElement("pessoa"))
    {
      Pessoa p;
      p.nome = e->Get<std::string>("nome");
      if (e->HasAttribute("v")) {p.v_nom = e->Get<double>("v");}
      std::istringstream in(e->Get<std::string>());
      double x, y, pausa;
      while (in >> x >> y >> pausa) {p.pts.emplace_back(x, y, pausa);}
      if (p.pts.size() < 2) {
        gzerr << "[people_bodies] " << p.nome << ": rota com menos de 2 pontos" << std::endl;
        continue;
      }
      p.x = p.pts[0].X();
      p.y = p.pts[0].Y();
      p.yaw = std::atan2(p.pts[1].Y() - p.y, p.pts[1].X() - p.x);
      pessoas_.push_back(p);
    }
    conn_ = event::Events::ConnectWorldUpdateBegin(std::bind(&PeopleBodies::OnUpdate, this));
  }

private:
  bool Prepara()
  {
    for (auto & p : pessoas_) {
      p.actor = boost::dynamic_pointer_cast<physics::Actor>(world_->ModelByName(p.nome));
      p.corpo = world_->ModelByName(p.nome + "_corpo");
      if (!p.actor) {return false;}
      const auto anims = p.actor->SkeletonAnimations();
      if (anims.find("walking") == anims.end()) {
        gzerr << "[people_bodies] " << p.nome << " sem a animacao 'walking'" << std::endl;
        return false;
      }
      p.tem_parada = anims.find("standing") != anims.end();
      p.traj.reset(new physics::TrajectoryInfo());
      p.traj->type = "walking";
      p.traj->duration = 1.0;
      p.actor->SetCustomTrajectory(p.traj);
    }
    gzmsg << "[people_bodies] " << pessoas_.size() << " pessoas, ceder=" << (ceder_ ? "sim" : "nao")
          << ", animacao parada=" << (!pessoas_.empty() && pessoas_[0].tem_parada ? "sim" : "nao") << std::endl;
    return true;
  }

  // a empilhadeira esta no caminho a frente da pessoa? Um ponto a frente bloqueia so se estiver dentro do
  // contorno (com a folga) e mais fundo que a posicao atual: se o robo girou/andou ate encostar nela, ela
  // pode sair andando para longe dele (sem isso todos os sentidos ficavam bloqueados e os dois travavam).
  bool Bloqueada(const Pessoa & p) const
  {
    if (!robo_) {return false;}
    const auto r = robo_->WorldPose();
    const double rx = r.Pos().X(), ry = r.Pos().Y(), c = std::cos(r.Rot().Yaw()), s = std::sin(r.Rot().Yaw());
    // distancia com sinal ao contorno aumentado (negativa = dentro)
    auto dist = [&](double px, double py) {
      const double dx = px - rx, dy = py - ry;
      const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
      const double cx = 0.5 * (kRobFront + kRobBack), hx = 0.5 * (kRobFront - kRobBack) + kMargin;
      const double qx = std::abs(lx - cx) - hx, qy = std::abs(ly) - (kRobHalf + kMargin);
      return std::hypot(std::max(qx, 0.0), std::max(qy, 0.0)) + std::min(std::max(qx, qy), 0.0);
    };
    // com o robo se mexendo ela nao entra na folga nem andando paralela a borda (caso visto: passou rente a
    // traseira de um robo encaixando a 0.1 m/s e encostou); com ele parado vale so "nao ir mais para dentro"
    const bool movendo = robo_->WorldLinearVel().Length() > 0.03 || std::abs(robo_->WorldAngularVel().Z()) > 0.05;
    const double d0 = dist(p.x, p.y);
    for (double d : kProbe) {
      const double dd = dist(p.x + d * std::cos(p.yaw), p.y + d * std::sin(p.yaw));
      if (dd < 0.0 && (dd < d0 - 0.01 || movendo)) {return true;}
    }
    return false;
  }

  void Avanca(Pessoa & p)
  {
    const int n = static_cast<int>(p.pts.size());
    if (p.idx + p.dir < 0 || p.idx + p.dir >= n) {p.dir = -p.dir;}
    p.idx += p.dir;
  }

  // pose da pessoa no frame do robo
  void Local(double px, double py, double & lx, double & ly) const
  {
    const auto r = robo_->WorldPose();
    const double c = std::cos(r.Rot().Yaw()), s = std::sin(r.Rot().Yaw());
    const double dx = px - r.Pos().X(), dy = py - r.Pos().Y();
    lx = c * dx + s * dy;
    ly = -s * dx + c * dy;
  }

  // Pessoa parada (ou esperando) na faixa de um robo parado: o robo espera por ela e ela por ele. Uma pessoa
  // real sai da frente: da um passo para o lado (para fora da faixa) e espera o robo passar.
  // ponto do trecho atual da rota (anterior -> proximo) fora do giro e da faixa do robo, o mais perto da pessoa.
  // A rota foi conferida longe de paredes e estantes (gen_people --check), entao andar por ela e seguro.
  bool SaidaPelaRota(const Pessoa & p, double meia, double & ox, double & oy) const
  {
    const int n = static_cast<int>(p.pts.size()), ant = p.idx - p.dir;
    if (ant < 0 || ant >= n) {return false;}
    const auto r = robo_->WorldPose();
    const auto & a = p.pts[ant];
    const auto & b = p.pts[p.idx];
    double melhor = 1e9;
    for (int i = 0; i <= 100; ++i) {
      const double t = i / 100.0, qx = a.X() + t * (b.X() - a.X()), qy = a.Y() + t * (b.Y() - a.Y());
      double lx, ly;
      Local(qx, qy, lx, ly);
      const bool faixa = lx > kRobBack - kLane && lx < kRobFront + kLane && std::abs(ly) < meia + 0.25;
      if (faixa || std::hypot(qx - r.Pos().X(), qy - r.Pos().Y()) < kGiroFora) {continue;}
      const double d = std::hypot(qx - p.x, qy - p.y);
      if (d < melhor) {melhor = d; ox = qx; oy = qy;}
    }
    return melhor < 1e9;
  }

  bool Desvia(Pessoa & p, double dt, double & v_des, double & giro)
  {
    if (!ceder_ || !robo_) {return false;}
    double lx, ly;
    Local(p.x, p.y, lx, ly);
    const double meia = kRobHalf + kMargin;
    const bool na_faixa = lx > kRobBack - kLane && lx < kRobFront + kLane && std::abs(ly) < meia + 0.25;
    const bool no_giro = std::hypot(lx, ly) < kGiro + kMargin;
    const bool robo_parado = robo_->WorldLinearVel().Length() < 0.10;
    if (!p.desvio) {
      p.atrapalha = ((na_faixa || no_giro) && robo_parado) ? p.atrapalha + dt : 0.0;
      if (p.atrapalha < kAtrapalha) {return false;}
      const double lado = ly >= 0.0 ? 1.0 : -1.0, lx_a = std::clamp(lx, kRobBack - kLane, kRobFront + kLane);
      const auto r = robo_->WorldPose();
      const double c = std::cos(r.Rot().Yaw()), s = std::sin(r.Rot().Yaw()), ly_a = lado * (meia + kLado);
      p.ax = r.Pos().X() + c * lx_a - s * ly_a;
      p.ay = r.Pos().Y() + s * lx_a + c * ly_a;
      // passo de lado que ainda fica dentro do giro: sai pela propria rota (se der)
      double ox, oy;
      if (std::hypot(p.ax - r.Pos().X(), p.ay - r.Pos().Y()) < kGiroFora && SaidaPelaRota(p, meia, ox, oy)) {
        p.ax = ox;
        p.ay = oy;
      }
      p.rx0 = r.Pos().X();
      p.ry0 = r.Pos().Y();
      p.desvio = true;
      p.pausa = 0.0;
      p.espera = 0.0;
      p.no_lado = 0.0;
    }
    const double dx = p.ax - p.x, dy = p.ay - p.y, dist = std::hypot(dx, dy);
    if (dist > kArrive) {
      const double err = Wrap(std::atan2(dy, dx) - p.yaw);
      giro = std::clamp(err, -kTurn * dt, kTurn * dt);
      p.yaw = Wrap(p.yaw + giro);
      v_des = std::min(0.8 * p.v_nom * std::max(0.0, std::cos(err)), std::sqrt(2.0 * kDec * 0.6 * dist) + 0.05);
    } else {
      p.no_lado += dt;
    }
    // volta a rota quando o robo se afastou (ou depois de um tempo, se ele ficou parado ali) e o caminho esta livre
    // "longe" = o robo saiu do lugar ou ela esta fora do giro e longe da faixa (a pose final do desvio ja e fora
    // do giro; sem exigir que o robo ande, ela voltava para dentro do giro assim que chegava)
    double gx, gy;
    Local(p.x, p.y, gx, gy);
    const auto r = robo_->WorldPose();
    const bool andou = std::hypot(r.Pos().X() - p.rx0, r.Pos().Y() - p.ry0) > 1.0;
    const bool longe = andou || std::hypot(gx, gy) > kGiroFora + 1.0;
    if ((longe || p.no_lado > kLadoMax) && !Bloqueada(p) && dist <= kArrive) {
      p.desvio = false;
      p.atrapalha = 0.0;
      return false;
    }
    return true;
  }

  void Passo(Pessoa & p, double dt)
  {
    double v_des = 0.0, giro = 0.0;
    if (Desvia(p, dt, v_des, giro)) {
      // andando para o lado ou esperando o robo passar
    } else if (p.pausa > 0.0) {
      p.pausa -= dt;
    } else {
      const auto & alvo = p.pts[p.idx];
      const double dx = alvo.X() - p.x, dy = alvo.Y() - p.y, dist = std::hypot(dx, dy);
      if (dist < kArrive) {
        p.pausa = alvo.Z();
        Avanca(p);
      } else {
        const double err = Wrap(std::atan2(dy, dx) - p.yaw);
        giro = std::clamp(err, -kTurn * dt, kTurn * dt);
        p.yaw = Wrap(p.yaw + giro);
        // vira andando; so gira parada quando o alvo esta para tras (meia-volta)
        v_des = p.v_nom * std::max(0.0, std::cos(err));
        // freia para chegar ao ponto: parada na rota ou meia-volta (pontas)
        const bool ponta = p.idx + p.dir < 0 || p.idx + p.dir >= static_cast<int>(p.pts.size());
        if (alvo.Z() > 0.0 || ponta) {v_des = std::min(v_des, std::sqrt(2.0 * kDec * 0.6 * dist) + 0.05);}
        if (ceder_ && Bloqueada(p)) {
          v_des = 0.0;
          p.espera += dt;
          if (p.espera > espera_max_) {   // desiste e volta pelo caminho de onde veio
            p.dir = -p.dir;
            Avanca(p);
            p.espera = 0.0;
          }
        } else {
          p.espera = 0.0;
        }
      }
    }
    p.v = v_des > p.v ? std::min(v_des, p.v + kAcc * dt) : std::max(v_des, p.v - kDec * dt);
    const double passo = p.v * dt;
    p.x += passo * std::cos(p.yaw);
    p.y += passo * std::sin(p.yaw);

    // animacao: passos proporcionais ao andado; parada usa 'standing' (se houver) ou mexe os pes ao girar
    if (p.v > 0.05 || !p.tem_parada) {
      p.traj->type = "walking";
      p.actor->SetScriptTime(p.actor->ScriptTime() + (passo + 0.25 * std::abs(giro)) * kAnimWalk);
    } else {
      p.traj->type = "standing";
      p.actor->SetScriptTime(p.actor->ScriptTime() + dt);
    }
    p.actor->SetWorldPose(ignition::math::Pose3d(p.x, p.y, altura_, IGN_PI_2, 0, p.yaw + IGN_PI_2), false, false);
    if (p.corpo) {p.corpo->SetWorldPose(ignition::math::Pose3d(p.x, p.y, 0, 0, 0, p.yaw));}
  }

  void OnUpdate()
  {
    const double t = world_->SimTime().Double();
    if (!pronto_) {
      if (!Prepara()) {return;}
      pronto_ = true;
      t_ant_ = t;
    }
    if (!robo_) {robo_ = world_->ModelByName(robo_nome_);}   // o robo e criado depois do mundo
    const double dt = t - t_ant_;
    if (dt < kDt) {return;}
    t_ant_ = t;
    for (auto & p : pessoas_) {Passo(p, std::min(dt, 0.1));}
  }

  physics::WorldPtr world_;
  physics::ModelPtr robo_;
  event::ConnectionPtr conn_;
  std::vector<Pessoa> pessoas_;
  std::string robo_nome_ = "forklift";
  bool ceder_ = true, pronto_ = false;
  double espera_max_ = 8.0, altura_ = 1.0, t_ant_ = 0.0;   // altura: quadril do walk.dae (raiz do esqueleto)
};
GZ_REGISTER_WORLD_PLUGIN(PeopleBodies)
}  // namespace gazebo
