/**
 * Recalage sur bordures, avant le match (docs/RECALAGE.md).
 *
 * Plaqué contre un mur, le robot connaît son cap (perpendiculaire au mur) et UNE coordonnée (le
 * mur ± la distance axe des roues -> face de contact). correct_pose (map_odom_publisher) corrige
 * alors map -> odom ; l'autre coordonnée est conservée.
 *
 * Les mouvements sont bloquants, comme les autres mouvements de GoalStrat : ils tournent dans
 * loop(). Les réponses des services et motors_current arrivent dans m_recalage_cb_group, traité
 * par un autre thread du MultiThreadedExecutor pendant que loop() attend.
 */

#include "goal_strategy/goal.h"
#include "goal_strategy/goal_logic.h"

#include <cmath>
#include <fstream>
#include <sstream>
#include <unistd.h>

namespace
{
/// Appelle un service et attend la réponse au plus a_timeout secondes. nullptr si pas de réponse.
template<typename Srv>
typename Srv::Response::SharedPtr callService(typename rclcpp::Client<Srv>::SharedPtr a_client,
                                              typename Srv::Request::SharedPtr a_request,
                                              double a_timeout)
{
    const auto l_timeout = std::chrono::duration<double>(a_timeout);
    if (!a_client->wait_for_service(l_timeout))
    {
        return nullptr;
    }
    // Pas de spin_until_future_complete : on est dans un callback, l'executor traite la réponse
    auto l_future = a_client->async_send_request(a_request);
    if (l_future.wait_for(l_timeout) != std::future_status::ready)
    {
        a_client->remove_pending_request(l_future);
        return nullptr;
    }
    return l_future.get();
}
} // namespace

/**
 * @brief Paramètres, services et topics du recalage, et lecture du fichier. Appelé depuis le
 * constructeur.
 */
void GoalStrat::initRecalage()
{
    // Lidar loc : AMCL publie map -> odom, le recalage est refusé
    m_use_lidar_loc = this->declare_parameter("recalage.use_lidar_loc", false);
    // Pose de départ, passée par le launch (xRobotPos, yRobotPos, zRobotOrientation)
    m_start_pose.x = this->declare_parameter("start_pose.x", -1.25);
    m_start_pose.y = this->declare_parameter("start_pose.y", -0.75);
    m_start_pose.theta = this->declare_parameter("start_pose.theta", M_PI / 2);

    const auto l_path = this->declare_parameter("recalage.file", std::string(""));
    std::ifstream l_file(l_path);
    if (l_file.good())
    {
        std::stringstream l_content;
        l_content << l_file.rdbuf();
        m_recalage_config = recalage::load(l_content.str(), m_is_blue, m_start_pose);
    }
    else
    {
        m_recalage_config.error = "fichier '" + l_path + "' introuvable";
    }
    if (m_recalage_config.valid())
    {
        RCLCPP_INFO(this->get_logger(), "Recalage : %zu étapes", m_recalage_config.steps.size());
    }
    else
    {
        RCLCPP_ERROR(
          this->get_logger(), "Recalage indisponible : %s", m_recalage_config.error.c_str());
    }

    m_recalage_cb_group
      = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions l_options;
    l_options.callback_group = m_recalage_cb_group;

    m_correct_pose_client = this->create_client<krabi_msgs::srv::CorrectPose>(
      "correct_pose", rclcpp::ServicesQoS(), m_recalage_cb_group);
    // Core (main_strategy) : autorise les moteurs avant la tirette
    m_pre_match_motion_client = this->create_client<std_srvs::srv::SetBool>(
      "enable_pre_match_motion", rclcpp::ServicesQoS(), m_recalage_cb_group);
    m_motors_current_sub = this->create_subscription<krabi_msgs::msg::MotorsCurrent>(
      "motors_current",
      5,
      [this](krabi_msgs::msg::MotorsCurrent::SharedPtr a_msg)
      {
          // != 0 : la STM32 a détecté un calage et bloque la roue pendant ce nombre de ms
          m_wheels_stalled = a_msg->left_wheel_unstalled_in_ms != 0
                             && a_msg->right_wheel_unstalled_in_ms != 0;
      },
      l_options);

    // Pour l'IHM. Conservés pour les abonnés tardifs (IHM relancée...)
    const auto l_latched = rclcpp::QoS(1).transient_local();
    m_pre_match_state_pub
      = this->create_publisher<std_msgs::msg::String>("pre_match_state", l_latched);
    m_recalage_pose_pub
      = this->create_publisher<geometry_msgs::msg::PoseStamped>("recalage_pose", l_latched);
    if (m_recalage_config.valid() && !m_use_lidar_loc)
    {
        // Où poser le robot avant le recalage
        geometry_msgs::msg::PoseStamped l_pose;
        l_pose.header.frame_id = "map";
        l_pose.header.stamp = this->now();
        l_pose.pose.position.x = m_recalage_config.pose.x;
        l_pose.pose.position.y = m_recalage_config.pose.y;
        l_pose.pose.orientation.z = std::sin(m_recalage_config.pose.theta / 2.);
        l_pose.pose.orientation.w = std::cos(m_recalage_config.pose.theta / 2.);
        m_recalage_pose_pub->publish(l_pose);
    }
    publishPreMatchState();

    // Ne font que déposer une demande : le recalage s'exécute dans loop()
    m_recalage_sub = this->create_subscription<std_msgs::msg::Bool>(
      "recalage",
      5,
      [this](std_msgs::msg::Bool::SharedPtr a_msg)
      {
          std::string l_message; // déjà dans les logs
          if (a_msg->data)
          {
              requestRecalage(l_message);
          }
      },
      l_options);
    m_start_recalage_srv = this->create_service<std_srvs::srv::Trigger>(
      "start_recalage",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr a_res)
      { a_res->success = requestRecalage(a_res->message); },
      rclcpp::ServicesQoS(),
      m_recalage_cb_group);
}

/**
 * @brief Dépose une demande de recalage. Acceptée avec ou sans tirette ; refusée pendant
 * l'initialisation (pinces en mouvement), en match, ou si un recalage est en cours.
 */
bool GoalStrat::requestRecalage(std::string& a_message)
{
    const State l_state = m_state;
    bool l_accepted = false;
    if (matchStarted() || m_chrono_running
        || (l_state != State::WAIT_TIRETTE_IN && l_state != State::INIT
            && l_state != State::WAIT_TIRETTE))
    {
        a_message = "refusé : uniquement avant le match";
    }
    else if (l_state == State::INIT)
    {
        a_message = "refusé : initialisation en cours";
    }
    else if (m_recalage_busy || m_recalage_requested)
    {
        a_message = "refusé : un recalage est déjà en cours";
    }
    else if (m_use_lidar_loc)
    {
        a_message = "refusé : recalage désactivé avec use_lidar_loc (AMCL publie map->odom)";
    }
    else if (!m_recalage_config.valid())
    {
        a_message = "refusé : " + m_recalage_config.error;
    }
    else
    {
        m_recalage_requested = true;
        l_accepted = true;
        a_message = "accepté, résultat sur pre_match_state";
    }
    RCLCPP_INFO(this->get_logger(), "%s", a_message.c_str());
    return l_accepted;
}

/**
 * @brief Exécute le recalage demandé, s'il y en a un : la séquence, puis le retour à la pose de
 * départ. Appelé depuis loop().
 * @return true si un recalage a été exécuté
 */
bool GoalStrat::handleRecalageRequest()
{
    if (!m_recalage_requested)
    {
        return false;
    }
    // Occupé avant d'effacer la demande : requestRecalage() n'en accepte pas une seconde entre-temps
    m_recalage_busy = true;
    m_recalage_requested = false;
    if (matchStarted() || m_chrono_running)
    {
        m_recalage_busy = false;
        return false; // le match a démarré entre-temps : surtout ne pas écraser la pose
    }
    m_recalage_error.clear();
    m_recalage_step = "préparation";
    publishPreMatchState();

    // Avant d'activer les moteurs : la pose où le robot a été posé, puis une cible sur place
    // (sinon Core partirait vers son ancienne cible)
    const auto& l_pose = m_recalage_config.pose;
    bool l_ok = correctPose(l_pose.x, l_pose.y, l_pose.theta, true, true);
    if (l_ok)
    {
        stopRecalageMotion();
        l_ok = sleepUnlessMatch(0.2) && setPreMatchMotion(true);
    }
    if (l_ok)
    {
        const auto& l_steps = m_recalage_config.steps;
        const size_t l_total = l_steps.size() + 1; // + retour au départ
        RCLCPP_INFO(this->get_logger(), "Recalage (%s)", m_is_blue ? "bleu" : "jaune");
        for (size_t i = 0; l_ok && i < l_total; ++i)
        {
            const bool l_return = i == l_steps.size();
            m_recalage_step = std::to_string(i + 1) + "/" + std::to_string(l_total) + " "
                              + (l_return ? std::string("retour au départ") : l_steps[i].text);
            RCLCPP_INFO(this->get_logger(), "Étape %s", m_recalage_step.c_str());
            publishPreMatchState();

            if (l_return)
            {
                l_ok = goToPosition(m_start_pose.x, m_start_pose.y)
                       && alignInPlace(Angle(m_start_pose.theta));
            }
            else
            {
                const auto& l_step = l_steps[i];
                switch (l_step.type)
                {
                case recalage::Step::Type::WALL:
                    l_ok = recalageBordure(l_step.wall, l_step.clearance, !l_step.front);
                    break;
                case recalage::Step::Type::GOTO:
                    l_ok = goToPosition(l_step.x, l_step.y);
                    break;
                case recalage::Step::Type::ROTATE:
                    l_ok = alignInPlace(Angle(l_step.theta));
                    break;
                }
            }
            if (matchStarted())
            {
                l_ok = false;
                m_recalage_error = "interrompu, le match démarre";
            }
            else if (!l_ok)
            {
                m_recalage_error = "étape " + m_recalage_step + " : " + m_recalage_error;
            }
        }
        // Quel que soit le résultat : ne rien laisser traîner pour le match (vitesse forcée,
        // sens de marche imposé...)
        stopRecalageMotion();
        setPreMatchMotion(false);
    }
    updateCurrentPose();
    RCLCPP_INFO_STREAM(this->get_logger(),
                       "Recalage " << (l_ok ? "réussi" : "ÉCHEC : " + m_recalage_error)
                                   << ", pose : " << m_current_pose);

    if (!matchStarted())
    {
        m_recalage_done = l_ok;
        m_recalage_failure = l_ok                       ? ""
                             : m_recalage_error.empty() ? "cause inconnue"
                                                        : m_recalage_error;
    }
    m_recalage_busy = false;
    publishPreMatchState();
    return true;
}

/**
 * @brief Note la cause d'échec (la première : c'est la vraie cause).
 * @return false, pour écrire : return recalageFail("...");
 */
bool GoalStrat::recalageFail(const std::string& a_reason)
{
    if (matchStarted())
    {
        RCLCPP_INFO(this->get_logger(), "Recalage interrompu : le match démarre");
        return false;
    }
    RCLCPP_ERROR(this->get_logger(), "Recalage : %s", a_reason.c_str());
    if (m_recalage_error.empty())
    {
        m_recalage_error = a_reason;
    }
    return false;
}

/**
 * @brief État affiché par l'IHM : "état" ou "état: détail".
 * wait_tirette_in | init | ready | recalage | recalage_failed | match | end
 */
std::string GoalStrat::preMatchState() const
{
    const State l_state = m_state;
    if (l_state == State::EXIT)
    {
        return "end";
    }
    // Dès le retrait de la tirette, même si l'initialisation n'est pas finie. Et si goal_strat a
    // redémarré en plein match (il attend alors la tirette, mais le chrono de Core tourne).
    if (l_state == State::RUN || l_state == State::ALL_DONE || matchStarted() || m_chrono_running)
    {
        return "match";
    }
    if (l_state == State::INIT)
    {
        return "init";
    }
    if (m_recalage_busy)
    {
        return "recalage: " + m_recalage_step;
    }
    if (!m_recalage_failure.empty())
    {
        return "recalage_failed: " + m_recalage_failure;
    }
    const std::string l_text = l_state == State::WAIT_TIRETTE_IN ? "wait_tirette_in" : "ready";
    return m_recalage_done ? l_text + ": recalé" : l_text;
}

/**
 * @brief Publie l'état s'il a changé, ou dans tous les cas si a_repeat (1 Hz depuis publishAll :
 * l'IHM sait que le robot est vivant même si loop() est bloquée).
 * Appelé aussi depuis updateTirette() au départ du match : preMatchState() ne lit alors aucune
 * des chaînes réservées au thread de loop().
 */
void GoalStrat::publishPreMatchState(bool a_repeat)
{
    std::lock_guard<std::mutex> l_lock(m_pre_match_state_mutex);
    if (a_repeat && m_pre_match_state_sent.empty())
    {
        return; // constructeur pas fini
    }
    const std::string l_state = a_repeat ? m_pre_match_state_sent : preMatchState();
    if (!a_repeat && l_state == m_pre_match_state_sent)
    {
        return;
    }
    m_pre_match_state_sent = l_state;
    std_msgs::msg::String l_msg;
    l_msg.data = l_state;
    m_pre_match_state_pub->publish(l_msg);
}

/**
 * @brief Corrige la pose du robot dans map (map -> odom). Seuls x et/ou y sont remplacés selon
 * a_set_x / a_set_y ; le cap toujours.
 */
bool GoalStrat::correctPose(double a_x, double a_y, double a_theta, bool a_set_x, bool a_set_y)
{
    auto l_request = std::make_shared<krabi_msgs::srv::CorrectPose::Request>();
    l_request->x = a_x;
    l_request->y = a_y;
    l_request->theta = a_theta;
    l_request->set_x = a_set_x;
    l_request->set_y = a_set_y;
    l_request->set_theta = true;
    const auto l_res = callService<krabi_msgs::srv::CorrectPose>(
      m_correct_pose_client, l_request, m_recalage_config.settings.service_timeout);
    if (!l_res)
    {
        return recalageFail("pas de réponse de correct_pose (map_odom_publisher)");
    }
    if (!l_res->success)
    {
        return recalageFail("correct_pose a échoué : " + l_res->message);
    }
    usleep(100000); // le nouveau map -> odom arrive dans le buffer TF
    // La pose a sauté : nouvelle pose courante comme cible, sinon Core repartirait vers l'ancienne
    updateCurrentPose();
    m_goal_pose = m_current_pose;
    publishStratMovement();
    return true;
}

/**
 * @brief Active/désactive les moteurs avant le match, côté Core.
 */
bool GoalStrat::setPreMatchMotion(bool a_enable)
{
    auto l_request = std::make_shared<std_srvs::srv::SetBool::Request>();
    l_request->data = a_enable;
    const auto l_res = callService<std_srvs::srv::SetBool>(
      m_pre_match_motion_client, l_request, m_recalage_config.settings.service_timeout);
    return (l_res && l_res->success)
           || recalageFail("main_strat ne répond pas (enable_pre_match_motion)");
}

/**
 * @brief Arrête le robot sur place, sens de marche libre (quitte RECALAGE_BORDURE).
 */
void GoalStrat::stopRecalageMotion()
{
    updateCurrentPose();
    m_goal_pose = m_current_pose;
    override_gear = krabi_msgs::msg::StratMovement::FORWARD_OR_REVERSE;
    startAngular();
    publishStratMovement();
}

/**
 * @brief Attend en republiant l'ordre courant (Core coupe les moteurs s'il ne reçoit plus rien).
 * @return false si le match a démarré entre-temps
 */
bool GoalStrat::sleepUnlessMatch(double a_seconds)
{
    const auto l_end
      = std::chrono::steady_clock::now() + std::chrono::duration<double>(a_seconds);
    while (std::chrono::steady_clock::now() < l_end && !matchStarted())
    {
        publishStratMovement();
        usleep(50000);
    }
    return !matchStarted();
}

/**
 * @brief Va en (a_x, a_y) en ligne droite, en avant ou en arrière.
 */
bool GoalStrat::goToPosition(double a_x, double a_y)
{
    const Position l_target{ Distance(a_x), Distance(a_y) };
    updateCurrentPose();
    m_goal_pose.setPosition(l_target);
    m_goal_pose.setAngle(m_current_pose.getAngle());
    override_gear = krabi_msgs::msg::StratMovement::FORWARD_OR_REVERSE;
    startAngular();
    m_strat_mvnt.max_speed_at_arrival = 0.f;

    const double l_distance = (m_current_pose.getPosition() - l_target).getNorme();
    const auto l_deadline = this->now() + rclcpp::Duration::from_seconds(10. + 10. * l_distance);
    while (this->now() < l_deadline && !matchStarted())
    {
        publishStratMovement();
        usleep(50000);
        updateCurrentPose();
        if ((m_current_pose.getPosition() - l_target).getNorme() < REACH_DIST)
        {
            return true;
        }
    }
    char l_reason[96];
    snprintf(l_reason, sizeof(l_reason), "position (%.2f, %.2f) non atteinte (obstacle ?)", a_x, a_y);
    return recalageFail(l_reason);
}

/**
 * @brief Tourne sur place jusqu'au cap a_angle (cap de base_link). Contrairement à
 * alignWithAngle(), la cible reste la position courante, pas celle de l'étape en cours.
 */
bool GoalStrat::alignInPlace(Angle a_angle)
{
    updateCurrentPose();
    m_goal_pose.setPosition(m_current_pose.getPosition());
    m_goal_pose.setAngle(a_angle);
    // FORWARD : en mode orientation, Core vise goal_angle (+π si REVERSE). On veut le cap brut.
    override_gear = krabi_msgs::msg::StratMovement::FORWARD;
    startAngular();
    m_strat_mvnt.orient = krabi_msgs::msg::StratMovement::ORIENT_TOWARD_GOALPOSE_ORIENTATION;

    const auto l_deadline
      = this->now() + rclcpp::Duration::from_seconds(m_recalage_config.settings.align_timeout);
    while (this->now() < l_deadline && !matchStarted())
    {
        publishStratMovement();
        updateCurrentPose();
        if (isAlignedWithAngle(a_angle))
        {
            return true;
        }
        usleep(50000);
    }
    return recalageFail("rotation impossible (robot bloqué ?)");
}

/**
 * @brief Attend le contact avec le mur pendant la poussée.
 * Contact = déplacement < still_dist pendant still_time, ou les deux roues calées (STM32), et
 * seulement après un déplacement d'au moins min_push_dist : un robot qui ne démarre pas (PWM
 * trop faible, roues bloquées) est immobile sans être contre le mur.
 * L'immobilité est mesurée sur les dates des mesures d'odométrie, pas sur l'horloge : si
 * l'odométrie s'arrête (CAN coupé...), la pose se fige mais aucun contact n'est déclaré.
 */
bool GoalStrat::waitForWallContact()
{
    const auto& l_settings = m_recalage_config.settings;
    const auto l_deadline = this->now() + rclcpp::Duration::from_seconds(l_settings.push_timeout);
    // Date de la dernière mesure d'odométrie (odom -> base_link)
    const auto l_odom_stamp = [this](rclcpp::Time& a_stamp)
    {
        try
        {
            const auto l_tf
              = m_tf_buffer_->lookupTransform("odom", "base_link", tf2::TimePointZero);
            a_stamp = rclcpp::Time(l_tf.header.stamp, this->now().get_clock_type());
            return true;
        }
        catch (const tf2::TransformException&)
        {
            return false;
        }
    };

    updateCurrentPose();
    const Position l_start = m_current_pose.getPosition();
    // On ignore le tout début : le robot doit d'abord se mettre en mouvement
    if (!sleepUnlessMatch(l_settings.still_time))
    {
        return false;
    }
    updateCurrentPose();
    Position l_ref = m_current_pose.getPosition();
    rclcpp::Time l_stamp = this->now();
    l_odom_stamp(l_stamp);
    rclcpp::Time l_ref_stamp = l_stamp;
    bool l_has_moved = false;

    while (this->now() < l_deadline && !matchStarted())
    {
        publishStratMovement();
        usleep(50000);
        updateCurrentPose();
        if (!l_odom_stamp(l_stamp) || (this->now() - l_stamp).seconds() > 0.5)
        {
            return recalageFail("odométrie perdue");
        }
        l_has_moved = l_has_moved
                      || (m_current_pose.getPosition() - l_start).getNorme()
                           >= l_settings.min_push_dist;
        if (l_has_moved && m_wheels_stalled)
        {
            RCLCPP_INFO(this->get_logger(), "Recalage : contact (roues calées)");
            return true;
        }
        if ((m_current_pose.getPosition() - l_ref).getNorme() > l_settings.still_dist)
        {
            // Le robot bouge encore : on repart de cette position
            l_ref = m_current_pose.getPosition();
            l_ref_stamp = l_stamp;
        }
        else if (l_has_moved && (l_stamp - l_ref_stamp).seconds() >= l_settings.still_time)
        {
            RCLCPP_INFO(this->get_logger(), "Recalage : contact (robot immobile)");
            return true;
        }
    }
    if (matchStarted())
    {
        return false;
    }
    return recalageFail(l_has_moved ? "pas de contact avec le mur"
                                    : "le robot n'a pas bougé en poussant (déjà contre le mur ? "
                                      "roues bloquées ? PWM trop faible ?)");
}

/**
 * @brief Recalage sur un mur : s'aligne, pousse jusqu'au contact, corrige le cap et une
 * coordonnée, puis s'écarte du mur de a_clearance.
 * @param a_reverse true = contact par l'arrière (dos au mur), false = par l'avant
 */
bool GoalStrat::recalageBordure(Wall a_wall, double a_clearance, bool a_reverse)
{
    const auto& l_settings = m_recalage_config.settings;
    const bool l_x_wall = a_wall == Wall::X_MIN || a_wall == Wall::X_MAX;
    const double l_sign = (a_wall == Wall::X_MIN || a_wall == Wall::Y_MIN) ? 1. : -1.;
    // Cap qui pointe du mur vers l'intérieur de la table
    const double l_inward = l_x_wall ? (l_sign > 0 ? 0. : M_PI) : l_sign * M_PI / 2;
    // Dos au mur : on regarde vers l'intérieur. Face au mur : vers le mur.
    const Angle l_heading = AngleTools::wrapAngle(Angle(a_reverse ? l_inward : l_inward + M_PI));
    // Mur à ±1.5 (x) ou ±1 (y) ; base_link est à la distance de contact, côté intérieur
    const double l_offset
      = a_reverse ? l_settings.contact_offset_back : l_settings.contact_offset_front;
    const double l_coord = -l_sign * (l_x_wall ? 1.5 : 1.) + l_sign * l_offset;

    // 1. Perpendiculaire au mur
    if (!alignInPlace(l_heading))
    {
        return false;
    }

    // 2. Poussée (Core : PWM fixe et courant limité ; en simu, petite vitesse) jusqu'au contact
    m_wheels_stalled = false;
    recalage_bordure();
    override_gear = a_reverse ? krabi_msgs::msg::StratMovement::REVERSE
                              : krabi_msgs::msg::StratMovement::FORWARD;
    publishStratMovement();
    const bool l_contact = waitForWallContact();
    if (l_contact)
    {
        sleepUnlessMatch(l_settings.settle_time); // on laisse le robot se plaquer
    }

    // 3. Fin de poussée AVANT la correction : sinon l'odométrie bougerait encore (patinage en
    // simu) entre la correction et l'arrêt. Cible sur place, rotation bloquée.
    updateCurrentPose();
    m_goal_pose = m_current_pose;
    startAngular();
    m_strat_mvnt.orient = krabi_msgs::msg::StratMovement::STOP_ANGULAR;
    override_gear = krabi_msgs::msg::StratMovement::FORWARD_OR_REVERSE;
    publishStratMovement();
    // Attente que Core (boucle 100 ms) ait arrêté le robot
    if (!l_contact || !sleepUnlessMatch(std::max(l_settings.settle_time, 0.3)))
    {
        return false;
    }

    // 4. Garde-fou : une grosse correction veut dire mauvais mur, objet sur le trajet, ou robot
    // pas là où on le croyait
    updateCurrentPose();
    const double l_coord_error
      = std::abs((l_x_wall ? m_current_pose.getPosition().getX()
                           : m_current_pose.getPosition().getY())
                 - l_coord);
    const double l_angle_error
      = std::abs(static_cast<double>(AngleTools::diffAngle(l_heading, m_current_pose.getAngle())));
    if (l_coord_error > l_settings.max_correction_dist
        || l_angle_error > l_settings.max_correction_angle)
    {
        char l_reason[96];
        snprintf(l_reason,
                 sizeof(l_reason),
                 "correction refusée, trop grande (%.0f mm, %.0f deg)",
                 l_coord_error * 1000.,
                 l_angle_error * 180. / M_PI);
        return recalageFail(l_reason);
    }

    // 5. Correction de map -> odom : le cap et la coordonnée du mur
    if (!correctPose(l_coord, l_coord, static_cast<double>(l_heading), l_x_wall, !l_x_wall))
    {
        return false;
    }

    // 6. Dégagement : on s'éloigne du mur sans tourner (pas avanceDroit() : goToDroit() force
    // override_gear = REVERSE)
    updateCurrentPose();
    const Position l_target = goal_logic::straightLineTarget(m_current_pose.getPosition(),
                                                             m_current_pose.getAngle(),
                                                             Distance(a_clearance),
                                                             !a_reverse /* sensRecule */);
    m_goal_pose.setPosition(l_target);
    m_goal_pose.setAngle(m_current_pose.getAngle());
    override_gear = a_reverse ? krabi_msgs::msg::StratMovement::FORWARD
                              : krabi_msgs::msg::StratMovement::REVERSE;
    m_strat_mvnt.orient = krabi_msgs::msg::StratMovement::GO_TO_GOALPOSE_POSITION;

    const auto l_deadline = this->now() + rclcpp::Duration::from_seconds(3. + 10. * a_clearance);
    bool l_clear = false;
    while (!l_clear && this->now() < l_deadline && !matchStarted())
    {
        publishStratMovement();
        usleep(50000);
        updateCurrentPose();
        l_clear = (m_current_pose.getPosition() - l_target).getNorme() < REACH_DIST;
    }
    stopRecalageMotion();
    // La suite suppose le robot écarté du mur (place pour pivoter)
    return l_clear || recalageFail("dégagement du mur impossible (obstacle ?)");
}
