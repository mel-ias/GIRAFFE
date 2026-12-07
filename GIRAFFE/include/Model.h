


#include"LogfilePrinter.h"


#include <opencv2/opencv.hpp>
#include <unordered_set>
#include <tuple>
#include <vector>
#include <unordered_set>
#include <fstream>
#include <iomanip>
#include <string>
#include <filesystem>

namespace fs = std::filesystem;


class Model
{

public:
	Model(LogFile* _logfile);

	struct RayParams {
		double tol_px = 2.0;
		double depth_band_rel = 0.02;
		int    min_support = 1;
		double min_depth = 1e-6;
		bool   fit_plane = true;
		double plane_radius_px = 6.0;
		int    plane_min_pts = 6;
		double plane_max_rms = 0.05;
		double plane_min_cos = 0.2;
		double plane_max_extrap = 1.5;
		double sigma_px = 1.0;    // angenommene Messgenauigkeit der 2D-Bildpunkte [px]
		double quality_good = 0.05;   // u <= good -> Klasse 1 (Einheiten der Punktwolke, z. B. m)
		double quality_ok = 0.20;   // u <= ok   -> Klasse 2, sonst Klasse 3
	};

	struct PlaneFit {
		bool        ok = false;
		cv::Point3d point;
		cv::Vec3d   normal;
		double      rms = 0.0;
		double      incidence_deg = 0.0;
		int         n = 0;
	};

	struct ReferencedPoints {
		// bestehende Member
		std::vector<cv::Point2d> original_2D_image_pts;
		std::vector<cv::Point3d> corresponding_3D_image_pts_from_point_cloud;
		std::vector<cv::Point2d> corresponding_2D_image_pts_from_point_cloud;
		// neu
		std::vector<int>         original_idx;
		std::vector<int>         cloud_idx;
		std::vector<double>      ray_dist;
		std::vector<double>      depth;
		std::vector<int>         n_candidates;
		std::vector<int>         refined;
		std::vector<double>      plane_rms;
		std::vector<double>      incidence_deg;
		std::vector<cv::Vec3d>   plane_normal;
		std::vector<double> uncertainty;   // u
		std::vector<int>    quality;       // 1 / 2 / 3
	};

	static void to_camera_frame(const std::vector<cv::Point3d>& pts,
		const cv::Mat& rvec, const cv::Mat& tvec,
		std::vector<cv::Point3d>& pts_cam);

	void get_color_for(
		const std::vector<cv::Point3d>& point_cloud,
		const cv::Mat& image_for_color,
		std::vector<cv::Vec3b>& point_cloud_colors,
		std::vector<cv::Point2d>& image_coords_colors,
		const cv::Mat& cameraMatrix,
		const cv::Mat& distCoeffs,
		const cv::Mat& rvec,
		const cv::Mat& tvec);

	ReferencedPoints reference_points_by_rays(
		const std::vector<cv::Point3d>& point_cloud,
		const cv::Mat& cameraMatrix, const cv::Mat& distCoeffs,
		const cv::Mat& rvec, const cv::Mat& tvec,
		const cv::Size& image_size,
		const std::vector<cv::Point2d>& image_points,
		const RayParams& prm);

	static PlaneFit fit_plane_and_intersect(std::vector<cv::Point3d> pts,
		const cv::Point3d& ray_dir,
		const RayParams& prm);

	void export_point_cloud_recolored(
		const fs::path& path_working_directory,
		const std::vector<cv::Point3d>& point_cloud,
		const std::vector<cv::Vec3b>& point_cloud_colors,
		const std::vector<cv::Point2d>& image_coords_colors,
		const double shifter_x,
		const double shifter_y,
		const double shifter_z);


private:
	LogFile* logfile;
	const std::string TAG = "Modell_OCV:\t\t";
};