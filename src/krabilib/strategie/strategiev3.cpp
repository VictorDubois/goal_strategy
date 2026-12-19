#include "krabilib/strategie/strategiev3.h"

#include "krabilib/strategie/dijkstra.h"
#include "krabilib/strategie/etape.h"

#include "rclcpp/logging.hpp"

StrategieV3::StrategieV3(bool isYellow, bool useXSymetry)
  : m_tableau_etapes_total(Etape::getTableauEtapesTotal())
{
    m_avoiding = false;
    m_etape_en_cours = 0;
    m_status_strat = 1;
    m_en_train_eviter_reculant = false;
    m_en_train_eviter_avancant = false;
    m_remaining_time_ms = 90 * 1000;
    m_yellow = isYellow;
    m_use_x_symetry = useXSymetry;
}

Etape* StrategieV3::getEtapeEnCours()
{
    return m_tableau_etapes_total[m_etape_en_cours];
}

Position StrategieV3::positionC(Distance x_yellow, Distance y_yellow)
{
    if (isYellow())
    {
        return Position(Distance(-x_yellow), y_yellow);
    }

    if (useXSymetry())
    {
        return Position(Distance(x_yellow), y_yellow);
    }

    return Position(Distance(-x_yellow), Distance(-y_yellow));
}

Position StrategieV3::positionC(double x_yellow, double y_yellow)
{
    return positionC(Distance(x_yellow), Distance(y_yellow));
}

void StrategieV3::loadGraph(const std::string& a_path,
                            const krabi_graph::ActionRegistry& a_registry)
{
    m_graph = krabi_graph::loadGraphFile(a_path, *this, a_registry);
    m_numero_etape_garage = m_graph.garage;
    m_nombre_etapes = Etape::getTotalEtapes();
}

int StrategieV3::etapeIndex(const std::string& a_id)
{
    auto it = m_graph.ids.find(a_id);
    if (it == m_graph.ids.end())
    {
        throw std::out_of_range("no etape with id '" + a_id + "' in the graph file");
    }
    return it->second;
}

Etape* StrategieV3::etape(const std::string& a_id)
{
    return Etape::get(etapeIndex(a_id));
}

double StrategieV3::graphConstant(const std::string& a_name)
{
    auto it = m_graph.constants.find(a_name);
    if (it == m_graph.constants.end())
    {
        throw std::out_of_range("no constant '" + a_name + "' in the graph file");
    }
    return it->second;
}

double StrategieV3::getRemainingTime()
{
    return m_remaining_time_ms / 1000.f;
}

void StrategieV3::setRemainingTime(int64_t time_in_ms)
{
    m_remaining_time_ms = time_in_ms;
}

bool StrategieV3::isYellow()
{
    return m_yellow;
}

bool StrategieV3::useXSymetry()
{
    return m_use_x_symetry;
}

void StrategieV3::robotVuDansCetteZone()
{
    Position l_position_etape_en_cours = m_tableau_etapes_total[m_etape_en_cours]->getPosition();
    for (int i = 0; i < m_nombre_etapes; i++)
    {
        Position l_position_etape = m_tableau_etapes_total[i]->getPosition();

        // Si l'etape est proche de l'étape où le robot allait
        if ((l_position_etape_en_cours - l_position_etape).getNorme() < 0.1) // moins de 10cm
        {
            m_tableau_etapes_total[i]->robotVu();
        }
    }
}

/**
 * @brief Recompute the next thing to do. Call once each time the robot reaches where
 * it was going (see GoalStrat::stateRun). Full walkthrough in docs/ENGINE.md (§3).
 *
 * Three branches:
 *   Phase A (m_avoiding): we failed to reach a node -> mark it / nearby nodes as
 *           "robot seen", backtrack to the parent, reroute with Dijkstra.
 *   Phase B (status == 2): arrived at an intermediate waypoint -> walk to the next
 *           hop (updateIntermedaire), keep the same goal.
 *   Phase C (status == 1): arrived at a goal -> finish/re-enable etapes, rescore,
 *           run Dijkstra and pick the next goal.
 *
 * @return 1 = heading to a goal, 2 = heading to an intermediate, -1 = nothing left.
 * Note: m_etape_en_cours is overloaded — "where we are" on entry, "next hop" on exit.
 */
int StrategieV3::update()
{
    // this->actionEtape[m_etape_en_cours]->reset();
    // this->actionGoto[m_etape_en_cours].reset();

    m_tableau_etapes_total[m_etape_en_cours]->reset();

    // ---- Phase A: avoiding — we just failed to reach m_etape_en_cours ----
    // Si on est en train d'éviter, on revient à l'étape précédente, et on marque l'étape comme
    // à éviter
    if (m_avoiding)
    {
        robotVuDansCetteZone();

        // m_tableau_etapes_total[m_etape_en_cours]->setState(-2);
        m_tableau_etapes_total[m_etape_en_cours]->getParent()->setParent(
          m_tableau_etapes_total[m_etape_en_cours]);
        m_etape_en_cours = m_tableau_etapes_total[m_etape_en_cours]->getParent()->getNumero();

        // On recalcul les distances par rapport à l'étape où l'on vient d'arriver
        m_dijkstra->setEtapeCourante(m_etape_en_cours);

        if (m_en_train_eviter_reculant)
        {
            m_en_train_eviter_reculant = false;
            m_en_train_eviter_avancant = true;

            // @TODO setGoBack to false
            // actionEtape[etapeEnCours]->setGoBack(false);
        }
        else
        {
            m_en_train_eviter_reculant = true;
            m_en_train_eviter_avancant = false;

            // @TODO setGoBack to true
            // actionEtape[etapeEnCours]->setGoBack(true);
        }

        // @TODO addTempAction

        // m_dijkstra->setEtapeCourante((m_tableau_etapes_total[m_etape_en_cours]->getParent()->getNumero()));
        if (m_dijkstra->run() != 0)
        {
            // Si run renvoit autre chose que 0, c'est que l'étape en cours a changée.
            // Cela arrive pour débloquer le robot
            // Etape* ancienneEtape = m_tableau_etapes_total[m_etape_en_cours];
            // m_etape_en_cours =
            // m_tableau_etapes_total[m_etape_en_cours]->getParent()->getNumero();
            /*this->actionEtape[m_etape_en_cours]->reset();
            this->actionGoto[m_etape_en_cours].reset();*/
            m_tableau_etapes_total[m_etape_en_cours]->reset();
        }

        // On retourne à l'étape intermédiaire précédente, en marche arrière

        m_avoiding = false;
        m_status_strat = 1;
    }
    else
    {
        // Pas en train d'eviter

        // On reset toute les directions à aller en marche avant
        for (int i = 0; i < m_nombre_etapes; i++)
        {
            /*actionGoto[i].setGoBack(false);
            actionEtape[i]->setGoBack(false);*/
            m_tableau_etapes_total[i]->setGoBack(false);
        }
        m_en_train_eviter_reculant = false;
        m_en_train_eviter_avancant = false;

        // ---- Phase B: arrived at an intermediate waypoint ----
        if (m_status_strat == 2) // Si on vient d'arriver à une étape intermédiare
        {
            this->updateIntermedaire();
        }
        // ---- Phase C: arrived at a goal -> choose the next one ----
        else // Sinon, statusStrat==1, et il faut donc choisir un nouvel objectif
        {
            // Si on n'était pas en train d'éviter
            if (!(m_en_train_eviter_reculant || m_en_train_eviter_avancant))
            {
                // L'objectif qu'on vient de remplir est maintenant un simple point de passage
                // m_tableau_etapes_total[m_etape_en_cours]->finir();//Vieux, on utilise
                // maintenant updateStock dans la strat de l'année en cours Idem pour les autres
                // étapes correspondant au même objectif
                for (int l_etape_liee :
                     m_tableau_etapes_total[m_etape_en_cours]->getEtapesLieesParFinirEtape())
                {
                    Etape::get(l_etape_liee)->finir();
                }

                for (auto& liaison :
                     m_tableau_etapes_total[m_etape_en_cours]->getLiaisonsARetirerApresFinirEtape())
                {
                    Etape::get(liaison.first)->removeVoisin(liaison.second, true);
                }

                for (int l_etape_a_activer :
                     m_tableau_etapes_total[m_etape_en_cours]->getEtapeActiveApres())
                {
                    Etape::get(l_etape_a_activer)->active();
                }

                // Mise à jour du stock et l'objectif qu'on vient de remplir est maintenant un
                // simple point de passage
                this->updateStock();

                // On est maintenant arrivé à l'étape de fin de l'action (en général c'est la
                // même étape, mais pas toujours, ex : les claps de 2015)
                m_etape_en_cours
                  = m_tableau_etapes_total[m_etape_en_cours]->getNumeroEtapeFinAction() == -1
                      ? m_etape_en_cours
                      : m_tableau_etapes_total[m_etape_en_cours]->getNumeroEtapeFinAction();
            }

            int score = 0;
            bool resteDesChosesAFaire = updateScores();

            // S'il n'y a plus d'objectif dans tout le graphe, on se replit vers une position où
            // on ne bloque pas l'adversaire. Sinon, il y a risque de prendre un avertissement
            // pour anti-jeu (évité de peu pour le premier match de Krabi 2014)
            if (!resteDesChosesAFaire)
            {
                for (int i = 0; i < m_nombre_etapes; i++)
                {
                    m_tableau_etapes_total[i]->oublieRobotVu();
                }
                resteDesChosesAFaire = updateScores();

                // S'il n'y a VRAIMENT plus rien à faire
                if (!resteDesChosesAFaire)
                {
                    // Si on est au garage, on s'arrête
                    if (m_etape_en_cours == m_numero_etape_garage)
                    {
                        m_status_strat = -1; // Plus rien à faire, on passe à l'action suivante
                                             // de stratégieV2

                        // Fin de StrategieV3
                        return m_status_strat;
                    }
                    else
                    {
                        // Sinon on y va
                        m_tableau_etapes_total[m_numero_etape_garage]->setScore(1000);
                    }
                }
            }

            // On recalcul les distances par rapport à l'étape où l'on vient d'arriver
            m_dijkstra->setEtapeCourante(m_etape_en_cours);
            m_tableau_etapes_total[m_etape_en_cours]->activeEtapesApres();

            if (m_dijkstra->run() != 0)
            {
                RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "m_dijkstra->run() != 0)");
                RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"),
                                   "m_etape_en_cours = " << m_etape_en_cours);
                RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"),
                                   "m_tableau_etapes_total[m_etape_en_cours] = "
                                     << m_tableau_etapes_total[m_etape_en_cours]);
                RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"),
                                   "m_tableau_etapes_total[m_etape_en_cours]->getAction() = "
                                     << m_tableau_etapes_total[m_etape_en_cours]->getAction());
                // Si run renvoit autre chose que 0, c'est que l'étape en cours a changée.
                // Cela arrive pour débloquer le robot
                // Etape* ancienneEtape = m_tableau_etapes_total[m_etape_en_cours];
                // m_etape_en_cours =
                // m_tableau_etapes_total[m_etape_en_cours]->getParent()->getNumero();
                m_tableau_etapes_total[m_etape_en_cours]->reset();
            }

            // On sélectionne l'objectif le plus prometteur : pas trop loin et qui rapporte.
            // Heuristic: 100000 - distance*1000 + score*1000 -> score dominates, distance
            // breaks ties (1 point ~= 1 m of detour). See docs/ENGINE.md (§4).
            int meilleurEtape = -1;
            int scoreMaxi = -100000;

            int scoreTypeEtape = 0;
            for (int i = 0; i < m_nombre_etapes; i++)
            {
                scoreTypeEtape = m_tableau_etapes_total[i]->getScore();
                //        score =
                //        modificateurTemporel*(10000-m_tableau_etapes_total[i]->getDistance() +
                //        scoreTypeEtape);
                score = (100000 - m_tableau_etapes_total[i]->getDistance() * 1000
                         + scoreTypeEtape * 1000);
                m_tableau_etapes_total[i]->setHeuristicScore(score);
                if ((scoreMaxi < score) && scoreTypeEtape
                    && (m_tableau_etapes_total[i]->getDistance() != -1))
                {
                    scoreMaxi = score;
                    meilleurEtape = i;
                }
            }

            if (meilleurEtape == -1)
            {
                if (m_etape_en_cours == m_numero_etape_garage)
                {
                    m_status_strat
                      = -1; // Plus rien à faire, on passe à l'action suivante de stratégieV2
                    return m_status_strat;
                }
                else
                {
                    meilleurEtape = m_numero_etape_garage;
                }
            }

            m_goal = meilleurEtape;
            m_status_strat = 2; // Jusqu'à preuve du contraire, la prochaine étape est une étape
                                // intermédiaire
            this->updateIntermedaire(); // On y va
        }
    }

    return m_status_strat;
}

void StrategieV3::collisionAvoided()
{
    m_avoiding = true;
}

// Walk the Dijkstra parent chain back from m_goal toward where we are, to set
// m_etape_en_cours to the next hop (and m_next_step to the one after). docs/ENGINE.md §3.
void StrategieV3::updateIntermedaire()
{
    // Note : le parent d'une étape est l'étape le rapprochant le plus de l'étape d'origine
    // Ainsi, le parent du parent du parent... de n'importe quelle étape est l'étape d'origine
    //(sauf peut être le parent de l'étape d'origine, mais on s'en fout

    int etapeOuOnVientDArriver = m_etape_en_cours;
    m_etape_en_cours = m_goal;
    m_next_step = -1;

    // Si la prochaine étape est le goal, alors au prochain update il faudra trouver un nouvel
    // objectif -> status = 1;
    if (((m_tableau_etapes_total[m_etape_en_cours]->getParent()->getNumero()))
        == etapeOuOnVientDArriver)
    {

        m_status_strat = 1;
    }

    // On cherche l'etape suivant vers l'etape - but
    while (((m_tableau_etapes_total[m_etape_en_cours]->getParent()->getNumero()))
           != etapeOuOnVientDArriver)
    {

        m_next_step = m_etape_en_cours;
        m_etape_en_cours = ((m_tableau_etapes_total[m_etape_en_cours]->getParent()->getNumero()));
    }

    if (m_status_strat == 1)
    {
        // On réalise l'action de l'étape - but

        // @TODO add temp action
    }
    else
    {
        // On ajoute l'action d'aller en ligne droite vers cette étape intermédiaire

        // @TODO add temp action
    }
}

void StrategieV3::startDijkstra()
{

    for (int i = 0; i < m_nombre_etapes; i++)
        m_tableau_etapes_total[i]->computeChildDistances();

    this->m_dijkstra = new Dijkstra(m_tableau_etapes_total, m_nombre_etapes);

    m_tableau_etapes_total[0]->setParent(
      m_tableau_etapes_total[0]); // Evite de planter si on detecte dès la première boucle (dans
                                  // le simu)

    m_dijkstra->setEtapeCourante(0);
}

void StrategieV3::updateStock()
{
    switch (m_tableau_etapes_total[m_etape_en_cours]->getEtapeType())
    {
    case Etape::DEPART:
        m_tableau_etapes_total[m_etape_en_cours]->setEtapeType(Etape::POINT_PASSAGE);
        break;
    // Certaines étapes restent en l'état après y être passé
    /*case Etape::ASSIETTE:
        // Une assiette reste une assiette
        break;*/
    default:
        m_tableau_etapes_total[m_etape_en_cours]->setEtapeType(Etape::POINT_PASSAGE);
        break;
    }
}

bool StrategieV3::updateScores()
{
    // Mise à jour du score correspondant à chaque étape
    // CETTE PARTIE EST A AMELIORER
    // on pourrait prendre en compte :
    // le fait le transporter un feu, ce qui active les objectifs de dépose done
    // le temps que prend chaque action
    // le temps restant done
    // la trajectoire de notre autre robot
    //...
    // C'est aussi utilisé pour savoir si on est dans un sous-graphe sans objectif,
    // et qu'il faut oublier qu'on a vu des robots
    int scoreTypeEtape = 0;
    // float modificateurTemporel = 1.f;

    bool resteDesChosesAFaire = false;
    for (int i = 0; i < m_nombre_etapes; i++)
    {
        scoreTypeEtape = this->getScoreEtape(i);
        if (scoreTypeEtape)
        {
            resteDesChosesAFaire = true;
        }
        this->m_tableau_etapes_total[i]->setScore(scoreTypeEtape);
    }
    return resteDesChosesAFaire;
}

void StrategieV3::setDistancesFromRobotsToEtapes(std::vector<Position> a_potential_other_robots)
{
    for (int i = 0; i < m_nombre_etapes; i++)
    {
        auto l_etape = m_tableau_etapes_total[i];

        float min_dist = 5000; // more than the size of the table
        for (auto l_potential_other_robot : a_potential_other_robots)
        {
            float relative_distance = (l_potential_other_robot - l_etape->getPosition()).getNorme();

            if (relative_distance < min_dist)
            {
                min_dist = relative_distance;
            }
        }
        l_etape->setDistanceToPotentialObstacle(min_dist);
    }
}
