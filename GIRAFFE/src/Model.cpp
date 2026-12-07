#include "Model.h"


Model::Model(LogFile* _logfile) {
	logfile = _logfile;
	logfile->append("");
	logfile->append(TAG + "Initialisation of Model");
}
	

//std::vector<int> Model::find_knn(
//	const std::vector<cv::Point2d>& image_points, 
//	const std::vector<cv::Point2d>& image_pixels) {
//
//	// Output array of matching indices
//	std::vector<int> indices(image_points.size());
//
//	// Prepare data for KD-tree by converting image_pixels to a single-channel Mat (type CV_32F)
//	cv::Mat image_pixels_mat(image_pixels.size(), 2, CV_32F);
//	for (size_t i = 0; i < image_pixels.size(); ++i) {
//		image_pixels_mat.at<float>(i, 0) = static_cast<float>(image_pixels[i].x);
//		image_pixels_mat.at<float>(i, 1) = static_cast<float>(image_pixels[i].y);
//	}
//
//	// Create KD-tree using FLANN with 2D points
//	cv::flann::KDTreeIndexParams indexParams;
//	cv::flann::Index kdtree(image_pixels_mat, indexParams);
//
//	// For each image point, find the nearest neighbor in the KD-tree
//	for (size_t i = 0; i < image_points.size(); ++i) {
//		std::vector<float> query = { static_cast<float>(image_points[i].x), static_cast<float>(image_points[i].y) };
//		std::vector<int> knn_indices(1);
//		std::vector<float> knn_dists(1);
//
//		// Perform knnSearch with k=1 to find the closest neighbor
//		kdtree.knnSearch(query, knn_indices, knn_dists, 1);
//
//		// Store the nearest neighbor index
//		indices[i] = knn_indices[0]; 
//	}
//
//	return indices; // Return the array of nearest neighbour indices
//}


void Model::get_color_for(
	const std::vector<cv::Point3d>& point_cloud,
	const cv::Mat& image_for_color,
	std::vector<cv::Vec3b>& point_cloud_colors,
	std::vector<cv::Point2d>& image_coords_colors,
	const cv::Mat& cameraMatrix, const cv::Mat& distCoeffs,
	const cv::Mat& rvec, const cv::Mat& tvec)
{
	point_cloud_colors.clear();
	image_coords_colors.clear();

	std::vector<cv::Point3d> pc;
	to_camera_frame(point_cloud, rvec, tvec, pc);

	std::vector<cv::Point2d> pix;
	cv::projectPoints(point_cloud, rvec, tvec, cameraMatrix, distCoeffs, pix);

	for (size_t i = 0; i < pix.size(); ++i) {
		const cv::Point2d& p = pix[i];
		const bool inside = pc[i].z > 0 && p.x >= 0 && p.y >= 0 &&
			p.x < image_for_color.cols && p.y < image_for_color.rows;
		if (inside) {
			point_cloud_colors.push_back(image_for_color.at<cv::Vec3b>(cv::Point((int)p.x, (int)p.y)));
			image_coords_colors.push_back(p);
		}
		else {
			point_cloud_colors.push_back(cv::Vec3b(0, 0, 0));
			image_coords_colors.push_back(cv::Point2d(-1, -1));
		}
	}
}

Model::PlaneFit Model::fit_plane_and_intersect(std::vector<cv::Point3d> pts,
	const cv::Point3d& d,
	const RayParams& prm)
{
	PlaneFit res;
	cv::Vec3d n;
	cv::Point3d c;
	double rms = 0.0;

	for (int iter = 0; iter < 2; ++iter) {
		if ((int)pts.size() < prm.plane_min_pts) return res;

		// Schwerpunkt und Kovarianz
		c = cv::Point3d(0, 0, 0);
		for (const auto& p : pts) c += p;
		c *= 1.0 / pts.size();

		cv::Matx33d C = cv::Matx33d::zeros();
		for (const auto& p : pts) {
			cv::Vec3d v(p.x - c.x, p.y - c.y, p.z - c.z);
			C += v * v.t();
		}
		C *= 1.0 / pts.size();

		// Eigenwerte absteigend, Eigenvektoren zeilenweise -> kleinster EW = Normale
		cv::Mat evals, evecs;
		cv::eigen(cv::Mat(C), evals, evecs);
		n = cv::Vec3d(evecs.at<double>(2, 0), evecs.at<double>(2, 1), evecs.at<double>(2, 2));
		rms = std::sqrt(std::max(0.0, evals.at<double>(2)));

		// 1. Durchlauf: Ausreißer trimmen und neu anpassen
		if (iter == 0) {
			std::vector<cv::Point3d> keep;
			keep.reserve(pts.size());
			for (const auto& p : pts) {
				const double r = std::abs(n.dot(cv::Vec3d(p.x - c.x, p.y - c.y, p.z - c.z)));
				if (r <= 2.5 * rms + 1e-12) keep.push_back(p);
			}
			if (keep.size() != pts.size()) { pts.swap(keep); continue; }
		}
		break;
	}

	// Normale zur Kamera hin ausrichten (Strahl zeigt von der Kamera weg -> n·d < 0)
	const cv::Vec3d dv(d.x, d.y, d.z);
	double nd = n.dot(dv);
	if (nd > 0) { n = -n; nd = -nd; }
	const double cos_inc = std::abs(nd);

	if (rms > prm.plane_max_rms || cos_inc < prm.plane_min_cos) return res;

	// Strahl X = s*d, Ebene n·(X - c) = 0  ->  s = n·c / n·d
	const double s = n.dot(cv::Vec3d(c.x, c.y, c.z)) / nd;
	if (s <= 0) return res;
	const cv::Point3d X = d * s;

	// keine Extrapolation weit über die Stützpunkte hinaus
	double max_ext = 0.0;
	for (const auto& p : pts) max_ext = std::max(max_ext, cv::norm(p - c));
	if (cv::norm(X - c) > prm.plane_max_extrap * max_ext) return res;

	res.ok = true;
	res.point = X;
	res.normal = n;
	res.rms = rms;
	res.incidence_deg = std::acos(std::min(1.0, cos_inc)) * 180.0 / CV_PI;
	res.n = (int)pts.size();
	return res;
}


Model::ReferencedPoints Model::reference_points_by_rays(
	const std::vector<cv::Point3d>& point_cloud,
	const cv::Mat& cameraMatrix, const cv::Mat& distCoeffs,
	const cv::Mat& rvec, const cv::Mat& tvec,
	const cv::Size& image_size,
	const std::vector<cv::Point2d>& image_points,
	const RayParams& prm)
{
	ReferencedPoints out;
	if (image_points.empty() || point_cloud.empty()) return out;

	// ---- Pose als Matrix/Vektor (zum Zurückrechnen in das Objektsystem) ----
	cv::Mat Rm, tm;
	cv::Rodrigues(rvec, Rm);
	Rm.convertTo(Rm, CV_64F);
	tvec.convertTo(tm, CV_64F);
	tm = tm.reshape(1, 3);
	const cv::Matx33d R(Rm.ptr<double>());
	const cv::Vec3d   t(tm.ptr<double>());
	auto to_obj = [&](const cv::Point3d& p) {
		cv::Vec3d v = R.t() * cv::Vec3d(p.x - t[0], p.y - t[1], p.z - t[2]);
		return cv::Point3d(v[0], v[1], v[2]);
		};

	// ---- 1) Punktwolke ins Kamerasystem, nur Punkte vor der Kamera behalten ----
	std::vector<cv::Point3d> pc_all;
	to_camera_frame(point_cloud, rvec, tvec, pc_all);

	std::vector<cv::Point3d> pc;      // Kamerasystem, nur z > min_depth
	std::vector<int> pc_idx;          // Index in point_cloud
	pc.reserve(pc_all.size());
	pc_idx.reserve(pc_all.size());
	for (size_t i = 0; i < pc_all.size(); ++i) {
		if (pc_all[i].z > prm.min_depth) {
			pc.push_back(pc_all[i]);
			pc_idx.push_back((int)i);
		}
	}
	if (pc.empty()) return out;

	// ---- 2) Pixelposition inkl. Verzeichnung (gleiches Modell wie die gemessenen Punkte) ----
	std::vector<cv::Point2d> pix;
	cv::projectPoints(pc, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), cameraMatrix, distCoeffs, pix);

	// ---- 3) Pixelgitter (CSR-Layout); Zellgröße >= größter Suchradius -> 3x3 Zellen genügen ----
	const double f = 0.5 * (cameraMatrix.at<double>(0, 0) + cameraMatrix.at<double>(1, 1));
	const double tan_a = prm.tol_px / f;
	const double r_search = 1.5 * prm.tol_px;                    // Reserve für Verzeichnung
	const double r_plane_px = prm.fit_plane ? prm.plane_radius_px + r_search : 0.0;
	const double cell = std::max({ 1.0, r_search, r_plane_px });
	const double margin = cell;
	const int gw = (int)((image_size.width + 2 * margin) / cell) + 1;
	const int gh = (int)((image_size.height + 2 * margin) / cell) + 1;

	auto cell_xy = [&](const cv::Point2d& p, int& cx, int& cy) -> bool {
		cx = (int)std::floor((p.x + margin) / cell);
		cy = (int)std::floor((p.y + margin) / cell);
		return cx >= 0 && cy >= 0 && cx < gw && cy < gh;
		};

	std::vector<int> start(gw * gh + 1, 0);
	for (const auto& p : pix) {
		int cx, cy;
		if (cell_xy(p, cx, cy)) start[cy * gw + cx + 1]++;
	}
	for (size_t i = 1; i < start.size(); ++i) start[i] += start[i - 1];
	std::vector<int> items(start.back());
	std::vector<int> fill(start.begin(), start.end() - 1);
	for (size_t j = 0; j < pix.size(); ++j) {
		int cx, cy;
		if (cell_xy(pix[j], cx, cy)) items[fill[cy * gw + cx]++] = (int)j;
	}

	// Besucher: ruft fn(point_index) für alle Punkte in den 3x3 Zellen um (cx, cy)
	auto visit = [&](int cx, int cy, auto&& fn) {
		for (int yy = std::max(0, cy - 1); yy <= std::min(gh - 1, cy + 1); ++yy)
			for (int xx = std::max(0, cx - 1); xx <= std::min(gw - 1, cx + 1); ++xx)
				for (int s = start[yy * gw + xx]; s < start[yy * gw + xx + 1]; ++s)
					fn(items[s]);
		};

	// ---- 4) Strahlrichtungen: undistortPoints liefert normierte Koordinaten (x/z, y/z) ----
	std::vector<cv::Point2d> rays_n;
	cv::undistortPoints(image_points, rays_n, cameraMatrix, distCoeffs);

	struct Cand { int j; double depth; double perp; };
	std::vector<Cand> cand;

	for (size_t k = 0; k < image_points.size(); ++k) {

		const cv::Point3d d0(rays_n[k].x, rays_n[k].y, 1.0);
		const cv::Point3d d = d0 * (1.0 / std::sqrt(d0.dot(d0)));    // Einheitsrichtung im Kamerasystem

		int cx, cy;
		if (!cell_xy(image_points[k], cx, cy)) continue;

		// ---- 5) Kandidaten im Kegel um den Strahl ----
		cand.clear();
		visit(cx, cy, [&](int j) {
			const double dx = pix[j].x - image_points[k].x;
			const double dy = pix[j].y - image_points[k].y;
			if (dx * dx + dy * dy > r_search * r_search) return;      // billiger Vortest im Bild

			const double along = pc[j].dot(d);                        // Tiefe entlang des Strahls
			if (along <= prm.min_depth) return;
			const cv::Point3d perp_v = pc[j] - d * along;
			const double perp = std::sqrt(perp_v.dot(perp_v));        // Lotabstand Punkt-Strahl
			if (perp > along * tan_a) return;                         // Kegelkriterium
			cand.push_back({ j, along, perp });
			});
		if (cand.empty()) continue;

		std::sort(cand.begin(), cand.end(), [](const Cand& a, const Cand& b) { return a.depth < b.depth; });

		// ---- 6) vorderste Gruppe mit ausreichender Unterstützung ----
		int front = -1;
		for (size_t a = 0; a < cand.size(); ++a) {
			const double z_max = cand[a].depth * (1.0 + prm.depth_band_rel);
			int support = 0;
			for (size_t b = a; b < cand.size() && cand[b].depth <= z_max; ++b) support++;
			if (support >= prm.min_support) { front = (int)a; break; }
		}
		if (front < 0) continue;

		// in dieser Gruppe: Punkt mit kleinstem Lotabstand zum Strahl = Seed
		const double z_max = cand[front].depth * (1.0 + prm.depth_band_rel);
		size_t best = (size_t)front;
		for (size_t b = (size_t)front; b < cand.size() && cand[b].depth <= z_max; ++b)
			if (cand[b].perp < cand[best].perp) best = b;

		const int j = cand[best].j;
		cv::Point3d X_cam = pc[j];                    // Standard: Wolkenpunkt (Seed)
		double depth_out = cand[best].depth;
		PlaneFit pf;

		// ---- 7) Ebenenschätzung um den Seed, Strahl-Ebenen-Schnitt ----
		if (prm.fit_plane) {
			const double R3 = prm.plane_radius_px * pc[j].z / f;      // Stützradius im Objektraum
			std::vector<cv::Point3d> support;
			visit(cx, cy, [&](int jj) {
				const double dx = pix[jj].x - image_points[k].x;
				const double dy = pix[jj].y - image_points[k].y;
				if (dx * dx + dy * dy > r_plane_px * r_plane_px) return;
				const cv::Point3d dv = pc[jj] - pc[j];
				if (dv.dot(dv) <= R3 * R3) support.push_back(pc[jj]);
				});

			pf = fit_plane_and_intersect(support, d, prm);
			if (pf.ok) {
				X_cam = pf.point;
				depth_out = std::sqrt(pf.point.dot(pf.point));        // Abstand entlang Strahl
			}
		}

		// Entfernung des zugeordneten Punktes zum Projektionszentrum (Kamerasystem: Ursprung = Projektionszentrum),
		// einheitlich für Ebenenschnitt und direkten Wolkenpunkt
		depth_out = std::sqrt(X_cam.dot(X_cam));

		// ---- 7b) Qualitätsmaß ----
		const double gsd = depth_out / f;                  // Objektstrecke pro Pixel in dieser Entfernung
		double u_depth;
		if (pf.ok) {
			const double cos_inc = std::max(std::cos(pf.incidence_deg * CV_PI / 180.0), prm.plane_min_cos);
			u_depth = pf.rms / cos_inc;
		}
		else {
			u_depth = 3.0 * std::max(cand[best].perp, gsd);
		}
		const double u_lat = gsd * prm.sigma_px;
		const double u = std::sqrt(u_lat * u_lat + u_depth * u_depth);

		int q = (u <= prm.quality_good) ? 1 : (u <= prm.quality_ok) ? 2 : 3;
		if (!pf.ok) q = std::max(q, 2);
		if (pf.ok && pf.incidence_deg > 70.0) q = std::max(q, 2);
		if (!pf.ok && (int)cand.size() < 2) q = 3;

		// ---- 8) Ausgabe (3D-Punkt im Objektsystem der Punktwolke) ----
		out.original_idx.push_back((int)k);
		out.original_2D_image_pts.push_back(image_points[k]);
		out.cloud_idx.push_back(pc_idx[j]);
		out.corresponding_3D_image_pts_from_point_cloud.push_back(pf.ok ? to_obj(X_cam) : point_cloud[pc_idx[j]]);
		out.corresponding_2D_image_pts_from_point_cloud.push_back(pix[j]);
		out.ray_dist.push_back(cand[best].perp);      // Lotabstand des Seed-Punkts zum Strahl
		out.depth.push_back(depth_out);
		out.n_candidates.push_back((int)cand.size());
		out.refined.push_back(pf.ok ? 1 : 0);
		out.plane_rms.push_back(pf.ok ? pf.rms : -1.0);
		out.incidence_deg.push_back(pf.ok ? pf.incidence_deg : -1.0);
		out.uncertainty.push_back(u);
		out.quality.push_back(q);
		if (pf.ok) {
			const cv::Vec3d n_obj = R.t() * pf.normal;
			out.plane_normal.push_back(n_obj);
		}
		else {
			out.plane_normal.push_back(cv::Vec3d(0, 0, 0));
		}
	}

	return out;
}


//Model::ReferencedPoints Model::get_color_for(
//	std::vector<cv::Point3d>& point_cloud, // 3D point cloud to project
//	const cv::Mat& image_for_color, // Image from which to retrieve color
//	std::vector<cv::Vec3b>& point_cloud_colors, // Vector to store colors of projected points
//	std::vector<cv::Point2d>& image_coords_colors, // Vector to store valid image coordinates
//	const bool fix_aspect_ratio, // Flag to fix aspect ratio (fx=fy) 
//	const cv::Mat& cameraMatrix, 
//	const cv::Mat& distCoeffs, 
//	const cv::Mat& rvec,
//	const cv::Mat& tvec,
//	const std::vector<cv::Point2d>& image_points) // 2D image points to find nearest neighbors for
//{
//
//	std::vector<cv::Point2d> image_pixels; // projected 2d coordinates of the point cloud in image space
//	std::vector<std::pair<cv::Point3d, int>> image_points_projected; // Projected points with indices
//	std::unordered_set<std::string> unique_points; // Track unique projected points for debugging or filtering
//
//	// Project 3D point cloud into the image coordinates
//	cv::projectPoints(point_cloud, rvec, tvec, cameraMatrix, distCoeffs, image_pixels, cv::noArray(), fix_aspect_ratio);
//
//	// Retrieve color from the image at each projected point
//	for (size_t i = 0; i < image_pixels.size(); ++i) {
//		cv::Point2d pixel = image_pixels[i];
//
//		// Check if the projected pixel is within the bounds of the image
//		if (pixel.x >= 0 && pixel.y >= 0 && pixel.x < image_for_color.cols && pixel.y < image_for_color.rows) {
//			// Fetch color at the projected pixel
//			point_cloud_colors.push_back(image_for_color.at<cv::Vec3b>(cv::Point(pixel.x, pixel.y)));
//			image_coords_colors.push_back(pixel); // Save valid coordinates for reference
//		}
//		else {
//			// If out of bounds, assign a default color (e.g., black) and mark coordinates as invalid
//			point_cloud_colors.push_back(cv::Vec3b(0, 0, 0));
//			image_coords_colors.push_back(cv::Point2d(-1, -1)); // Mark invalid coordinates
//		}
//	}
//	
//	Model::ReferencedPoints referenced_pts; // Structure to store matching points
//
//	// If no original 2D points are provided, return immediately
//	if (image_points.empty()) {
//		return referenced_pts;
//	}
//
//	// Find nearest neighbors between original 2D points and projected points
//	std::vector<int> indices = find_knn(image_points, image_pixels);
//
//	// Collect matched points
//	int img_pts_counter = 0;
//	for (int ind : indices) {
//		referenced_pts.original_2D_image_pts.push_back(image_points[img_pts_counter]);
//		referenced_pts.corresponding_3D_image_pts_from_point_cloud.push_back(point_cloud[ind]);
//		referenced_pts.corresponding_2D_image_pts_from_point_cloud.push_back(image_pixels[ind]);
//		img_pts_counter++;	
//	}
//	return referenced_pts; // Return the structure containing matched points and their references
//}

void Model::to_camera_frame(const std::vector<cv::Point3d>& pts,
	const cv::Mat& rvec, const cv::Mat& tvec,
	std::vector<cv::Point3d>& pts_cam) {
	cv::Mat R, t;
	cv::Rodrigues(rvec, R);
	R.convertTo(R, CV_64F);
	tvec.convertTo(t, CV_64F);
	t = t.reshape(1, 3);
	const double* r = R.ptr<double>();
	const double* tt = t.ptr<double>();
	pts_cam.resize(pts.size());
	for (size_t i = 0; i < pts.size(); ++i) {
		const auto& p = pts[i];
		pts_cam[i] = cv::Point3d(
			r[0] * p.x + r[1] * p.y + r[2] * p.z + tt[0],
			r[3] * p.x + r[4] * p.y + r[5] * p.z + tt[1],
			r[6] * p.x + r[7] * p.y + r[8] * p.z + tt[2]);
	}
}


void Model::export_point_cloud_recolored(
	const fs::path& workingDirectory,
	const std::vector<cv::Point3d>& point_cloud,
	const std::vector<cv::Vec3b>& point_cloud_colors,
	const std::vector<cv::Point2d>& image_coords_colors,
	const double shifter_x,
	const double shifter_y,
	const double shifter_z) {

	// Build the full path for the output file
	fs::path outputFilePath = workingDirectory / "recolored_pcl.txt";

	// Open output file stream
	std::ofstream outStream(outputFilePath);

	// Check if the file opened successfully
	if (!outStream.is_open()) {
		throw std::runtime_error("Could not open output file for writing: " + outputFilePath.string());
	}

	// Output point cloud to file with coordinate shifting
	for (size_t i = 0; i < point_cloud.size(); ++i) {
		const cv::Point3d& p = point_cloud[i];
		const cv::Vec3b& c = point_cloud_colors[i];
		const cv::Point2d& imgP = image_coords_colors[i];

		// Check for non-zero color values
		if (c[0] > 0 || c[1] > 0 || c[2] > 0) {
			outStream << std::fixed << std::setprecision(4)
				<< p.x + shifter_x << ","
				<< p.y + shifter_y << ","
				<< p.z + shifter_z << ","
				<< static_cast<unsigned int>(c[2]) << ","
				<< static_cast<unsigned int>(c[1]) << ","
				<< static_cast<unsigned int>(c[0]) << ","
				<< std::fixed << imgP.x << ","
				<< std::fixed << imgP.y << "\n";
		}
	}
	outStream.close();
	logfile->append(TAG + "saved " + std::to_string(point_cloud.size()) + " points.");
}