#pragma once

/**
 * Séquence de recalage, lue dans un fichier YAML (config/recalage_2026.yaml).
 *
 * Sans ROS, comme goal_logic : testable seul (test/test_recalage_sequence.cpp).
 * Documentation pour l'utilisateur : commentaires de config/recalage_2026.yaml.
 *
 * Une erreur dans le fichier désactive le recalage (message dans Config::error), sans toucher au
 * reste de la stratégie.
 */

#include <string>
#include <vector>

/// Bordures de la table, dans le repère map (origine au centre, table 3 m x 2 m)
enum class Wall
{
    X_MIN, // x = -1.5
    X_MAX, // x = +1.5
    Y_MIN, // y = -1.0
    Y_MAX  // y = +1.0
};

namespace recalage
{

struct Pose2D
{
    double x = 0.;
    double y = 0.;
    double theta = 0.; // rad
};

struct Step
{
    enum class Type
    {
        WALL,  // dos au mur, correction, dégagement
        GOTO,  // aller en (x, y)
        ROTATE // s'orienter vers theta
    };
    Type type = Type::GOTO;
    Wall wall = Wall::X_MIN;
    double clearance = 0.; // m
    bool front = false;    // contact par l'avant (par défaut : par l'arrière)
    double x = 0., y = 0.; // m
    double theta = 0.;     // rad
    std::string text;      // texte d'origine, pour les logs et l'IHM
};

/// Réglages (section "settings" du fichier, toutes les valeurs sont facultatives)
struct Settings
{
    double contact_offset_back = 0.104;   // m, axe des roues -> face arrière (mesuré)
    double contact_offset_front = 0.1195; // m, axe des roues -> face avant (start_ros_color.py)
    double min_push_dist = 0.02;        // m, déplacement minimal avant d'accepter un contact
    double still_dist = 0.002;          // m, déplacement maximal pour "immobile"
    double still_time = 0.3;            // s, immobile pendant ce temps = contact
    double settle_time = 0.2;           // s, poussée prolongée après le contact
    double push_timeout = 5.0;          // s
    double align_timeout = 5.0;         // s
    double service_timeout = 1.0;       // s, correct_pose et enable_pre_match_motion
    double max_correction_dist = 0.15;  // m, correction refusée au-delà
    double max_correction_angle = 0.35; // rad (en degrés dans le fichier)
};

/// Recalage prêt à l'emploi pour la couleur du robot
struct Config
{
    Settings settings;
    Pose2D pose;             // où on pose le robot
    std::vector<Step> steps; // le retour à la pose de départ n'en fait pas partie
    std::string error;       // vide si le fichier est utilisable

    bool valid() const
    {
        return error.empty() && !steps.empty();
    }
};

/// Lit une étape. En cas d'erreur, renvoie false et remplit a_error.
bool parseStep(const std::string& a_text, Step& a_step, std::string& a_error);

/// Symétrie bleu -> jaune (x -> -x, comme StrategieV3::positionC avec useXSymetry)
Pose2D mirror(const Pose2D& a_pose);
Step mirror(const Step& a_step);

/**
 * @param a_yaml contenu du fichier
 * @param a_is_blue couleur du robot : en jaune, la pose et la séquence sont symétrisées, sauf
 *                  pose_yellow / sequence_yellow qui sont prises telles quelles
 * @param a_start_pose pose de départ du launch (pour "pose: launch"), jamais symétrisée
 */
Config load(const std::string& a_yaml, bool a_is_blue, const Pose2D& a_start_pose);

} // namespace recalage
