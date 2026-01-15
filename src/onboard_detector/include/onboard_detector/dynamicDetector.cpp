/*
    FILE: dynamicDetector.cpp
    ---------------------------------
    function implementation of dynamic osbtacle detector
*/
#include <onboard_detector/dynamicDetector.h>

namespace onboardDetector{
    dynamicDetector::dynamicDetector(){
        this->ns_ = "onboard_detector";
        this->hint_ = "[onboardDetector]";
        this->targetDetected_ = false; // 添加检测状态变量初始化
        this->ballDetectionSource_ = "auto"; // 默认为自动模式
    }

    dynamicDetector::dynamicDetector(const ros::NodeHandle& nh){
        this->ns_ = "onboard_detector";
        this->hint_ = "[onboardDetector]";
        this->nh_ = nh;
        this->targetDetected_ = false; // 添加检测状态变量初始化
        this->ballDetectionSource_ = "auto"; // 默认为自动模式
        this->initParam();
        this->registerPub();
        this->registerCallback();
    }

    void dynamicDetector::initDetector(const ros::NodeHandle& nh){
        this->nh_ = nh;
        this->initParam();
        this->registerPub();
        this->registerCallback();
    }

    void dynamicDetector::initParam(){
        // localization mode
        if (not this->nh_.getParam(this->ns_ + "/localization_mode", this->localizationMode_)){
            this->localizationMode_ = 0;
            cout << this->hint_ << ": No localization mode option. Use default: pose" << endl;
        }
        else{
            cout << this->hint_ << ": Localizaiton mode: pose (0)/odom (1). Your option: " << this->localizationMode_ << endl;
        }   

        // depth topic name
        if (not this->nh_.getParam(this->ns_ + "/depth_image_topic", this->depthTopicName_)){
            this->depthTopicName_ = "/camera/depth/image_raw";
            cout << this->hint_ << ": No depth image topic name. Use default: /camera/depth/image_raw" << endl;
        }
        else{
            cout << this->hint_ << ": Depth topic: " << this->depthTopicName_ << endl;
        }

        // aligned depth topic name
        if (not this->nh_.getParam(this->ns_ + "/aligned_depth_image_topic", this->alignedDepthTopicName_)){
            this->alignedDepthTopicName_ = "/camera/aligned_depth_to_color/image_raw";
            cout << this->hint_ << ": No aligned depth image topic name. Use default: /camera/aligned_depth_to_color/image_raw" << endl;
        }
        else{
            cout << this->hint_ << ": Aligned depth topic: " << this->alignedDepthTopicName_ << endl;
        }

        // color topic name
        if (not this->nh_.getParam(this->ns_ + "/color_image_topic", this->colorImgTopicName_)){
            this->colorImgTopicName_ = "/camera/color/image_raw";
            cout << this->hint_ << ": No aligned depth image topic name. Use default: /camera/color/image_raw" << endl;
        }
        else{
            cout << this->hint_ << ": Color image topic: " << this->colorImgTopicName_ << endl;
        }

        if (this->localizationMode_ == 0){
            // odom topic name
            if (not this->nh_.getParam(this->ns_ + "/pose_topic", this->poseTopicName_)){
                this->poseTopicName_ = "/CERLAB/quadcopter/pose";
                cout << this->hint_ << ": No pose topic name. Use default: /CERLAB/quadcopter/pose" << endl;
            }
            else{
                cout << this->hint_ << ": Pose topic: " << this->poseTopicName_ << endl;
            }           
        }

        if (this->localizationMode_ == 1){
            // pose topic name
            if (not this->nh_.getParam(this->ns_ + "/odom_topic", this->odomTopicName_)){
                this->odomTopicName_ = "/CERLAB/quadcopter/odom";
                cout << this->hint_ << ": No odom topic name. Use default: /CERLAB/quadcopter/odom" << endl;
            }
            else{
                cout << this->hint_ << ": Odom topic: " << this->odomTopicName_ << endl;
            }
        }

        std::vector<double> depthIntrinsics (4);
        if (not this->nh_.getParam(this->ns_ + "/depth_intrinsics", depthIntrinsics)){
            cout << this->hint_ << ": Please check camera intrinsics!" << endl;
            exit(0);
        }
        else{
            this->fx_ = depthIntrinsics[0];
            this->fy_ = depthIntrinsics[1];
            this->cx_ = depthIntrinsics[2];
            this->cy_ = depthIntrinsics[3];
            cout << this->hint_ << ": fx, fy, cx, cy: " << "["  << this->fx_ << ", " << this->fy_  << ", " << this->cx_ << ", "<< this->cy_ << "]" << endl;
        }

        // depth scale factor
        if (not this->nh_.getParam(this->ns_ + "/depth_scale_factor", this->depthScale_)){
            this->depthScale_ = 1000.0;
            cout << this->hint_ << ": No depth scale factor. Use default: 1000." << endl;
        }
        else{
            cout << this->hint_ << ": Depth scale factor: " << this->depthScale_ << endl;
        }

        // depth min value
        if (not this->nh_.getParam(this->ns_ + "/depth_min_value", this->depthMinValue_)){
            this->depthMinValue_ = 0.2;
            cout << this->hint_ << ": No depth min value. Use default: 0.2 m." << endl;
        }
        else{
            cout << this->hint_ << ": Depth min value: " << this->depthMinValue_ << endl;
        }

        // depth max value
        if (not this->nh_.getParam(this->ns_ + "/depth_max_value", this->depthMaxValue_)){
            this->depthMaxValue_ = 5.0;
            cout << this->hint_ << ": No depth max value. Use default: 5.0 m." << endl;
        }
        else{
            cout << this->hint_ << ": Depth depth max value: " << this->depthMaxValue_ << endl;
        }

        // depth filter margin
        if (not this->nh_.getParam(this->ns_ + "/depth_filter_margin", this->depthFilterMargin_)){
            this->depthFilterMargin_ = 0;
            cout << this->hint_ << ": No depth filter margin. Use default: 0." << endl;
        }
        else{
            cout << this->hint_ << ": Depth filter margin: " << this->depthFilterMargin_ << endl;
        }

        // depth skip pixel
        if (not this->nh_.getParam(this->ns_ + "/depth_skip_pixel", this->skipPixel_)){
            this->skipPixel_ = 1;
            cout << this->hint_ << ": No depth skip pixel. Use default: 1." << endl;
        }
        else{
            cout << this->hint_ << ": Depth skip pixel: " << this->skipPixel_ << endl;
        }

        // ------------------------------------------------------------------------------------
        // depth image columns
        if (not this->nh_.getParam(this->ns_ + "/image_cols", this->imgCols_)){
            this->imgCols_ = 640;
            cout << this->hint_ << ": No depth image columns. Use default: 640." << endl;
        }
        else{
            cout << this->hint_ << ": Depth image columns: " << this->imgCols_ << endl;
        }

        // depth skip pixel
        if (not this->nh_.getParam(this->ns_ + "/image_rows", this->imgRows_)){
            this->imgRows_ = 480;
            cout << this->hint_ << ": No depth image rows. Use default: 480." << endl;
        }
        else{
            cout << this->hint_ << ": Depth image rows: " << this->imgRows_ << endl;
        }
        this->projPoints_.resize(this->imgCols_ * this->imgRows_ / (this->skipPixel_ * this->skipPixel_));
        this->pointsDepth_.resize(this->imgCols_ * this->imgRows_ / (this->skipPixel_ * this->skipPixel_));
        // ------------------------------------------------------------------------------------


        // transform matrix: body to camera
        std::vector<double> body2CamVec (16);
        if (not this->nh_.getParam(this->ns_ + "/body_to_camera", body2CamVec)){
            ROS_ERROR("[dynamicDetector]: Please check body to camera matrix!");
        }
        else{
            for (int i=0; i<4; ++i){
                for (int j=0; j<4; ++j){
                    this->body2Cam_(i, j) = body2CamVec[i * 4 + j];
                }
            }
        }
        
        std::vector<double> colorIntrinsics (4);
        if (not this->nh_.getParam(this->ns_ + "/color_intrinsics", colorIntrinsics)){
            cout << this->hint_ << ": Please check camera intrinsics!" << endl;
            exit(0);
        }
        else{
            this->fxC_ = colorIntrinsics[0];
            this->fyC_ = colorIntrinsics[1];
            this->cxC_ = colorIntrinsics[2];
            this->cyC_ = colorIntrinsics[3];
            cout << this->hint_ << ": fxC, fyC, cxC, cyC: " << "["  << this->fxC_ << ", " << this->fyC_  << ", " << this->cxC_ << ", "<< this->cyC_ << "]" << endl;
        }

        // transform matrix: body to camera color
        std::vector<double> body2CamColorVec (16);
        if (not this->nh_.getParam(this->ns_ + "/body_to_camera_color", body2CamColorVec)){
            ROS_ERROR("[dynamicDetector]: Please check body to camera color matrix!");
        }
        else{
            for (int i=0; i<4; ++i){
                for (int j=0; j<4; ++j){
                    this->body2CamColor_(i, j) = body2CamColorVec[i * 4 + j];
                }
            }
        }

        // Raycast max length
        if (not this->nh_.getParam(this->ns_ + "/raycast_max_length", this->raycastMaxLength_)){
            this->raycastMaxLength_ = 5.0;
            cout << this->hint_ << ": No raycast max length. Use default: 5.0." << endl;
        }
        else{
            cout << this->hint_ << ": Raycast max length: " << this->raycastMaxLength_ << endl;
        }

        // min num of points for a voxel to be occupied in voxel filter
        if (not this->nh_.getParam(this->ns_ + "/voxel_occupied_thresh", this->voxelOccThresh_)){
            this->voxelOccThresh_ = 10;
            cout << this->hint_ << ": No voxel_occupied_threshold. Use default: 10." << endl;
        }
        else{
            cout << this->hint_ << ": min num of points for a voxel to be occupied in voxel filter is set to be: " << this->voxelOccThresh_ << endl;
        }

        // ground height
        if (not this->nh_.getParam(this->ns_ + "/ground_height", this->groundHeight_)){
            this->groundHeight_ = 0.1;
            std::cout << this->hint_ << ": No ground height parameter. Use default: 0.1m." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Ground height is set to: " << this->groundHeight_ << std::endl;
        }

        // minimum number of points in each cluster
        if (not this->nh_.getParam(this->ns_ + "/dbscan_min_points_cluster", this->dbMinPointsCluster_)){
            this->dbMinPointsCluster_ = 18;
            cout << this->hint_ << ": No DBSCAN minimum point in each cluster parameter. Use default: 18." << endl;
        }
        else{
            cout << this->hint_ << ": DBSCAN Minimum point in each cluster is set to: " << this->dbMinPointsCluster_ << endl;
        }

        // search range
        if (not this->nh_.getParam(this->ns_ + "/dbscan_search_range_epsilon", this->dbEpsilon_)){
            this->dbEpsilon_ = 0.3;
            cout << this->hint_ << ": No DBSCAN epsilon parameter. Use default: 0.3." << endl;
        }
        else{
            cout << this->hint_ << ": DBSCAN epsilon is set to: " << this->dbEpsilon_ << endl;
        }  

        // IOU threshold
        if (not this->nh_.getParam(this->ns_ + "/filtering_BBox_IOU_threshold", this->boxIOUThresh_)){
            this->boxIOUThresh_ = 0.5;
            cout << this->hint_ << ": No threshold for boununding box IOU filtering parameter found. Use default: 0.5." << endl;
        }
        else{
            cout << this->hint_ << ": The threshold for boununding box IOU filtering is set to: " << this->boxIOUThresh_ << endl;
        }  

        // YOLO overwrite distance
        if (not this->nh_.getParam(this->ns_ + "/yolo_overwrite_distance", this->yoloOverwriteDistance_)){
            this->yoloOverwriteDistance_ = 3.5;
            cout << this->hint_ << ": No threshold for YOLO overwrite distance. Use default: 3.5m." << endl;
        }
        else{
            cout << this->hint_ << ": The YOLO overwrite distance is set to: " << this->yoloOverwriteDistance_ << endl;
        }  

        // tracking history size
        if (not this->nh_.getParam(this->ns_ + "/history_size", this->histSize_)){
            this->histSize_ = 5;
            std::cout << this->hint_ << ": No tracking history size parameter found. Use default: 5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The history for tracking is set to: " << this->histSize_ << std::endl;
        }  

        // prediction size
        if (not this->nh_.getParam(this->ns_ + "/prediction_size", this->predSize_)){
            this->predSize_ = 5;
            std::cout << this->hint_ << ": No prediction size parameter found. Use default: 5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The prediction size is set to: " << this->predSize_ << std::endl;
        }  

        // time difference
        if (not this->nh_.getParam(this->ns_ + "/time_difference", this->dt_)){
            this->dt_ = 0.033;
            std::cout << this->hint_ << ": No time difference parameter found. Use default: 0.033." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The time difference for the system is set to: " << this->dt_ << std::endl;
        }  

        // similarity threshold for data association 
        if (not this->nh_.getParam(this->ns_ + "/similarity_threshold", this->simThresh_)){
            this->simThresh_ = 0.9;
            std::cout << this->hint_ << ": No similarity threshold parameter found. Use default: 0.9." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The similarity threshold for data association is set to: " << this->simThresh_ << std::endl;
        }  

        // retrack similarity threshold
        if (not this->nh_.getParam(this->ns_ + "/retrack_similarity_threshold", this->simThreshRetrack_)){
            this->simThreshRetrack_ = 0.5;
            std::cout << this->hint_ << ": No similarity threshold parameter found. Use default: 0.5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The similarity threshold for data association is set to: " << this->simThreshRetrack_ << std::endl;
        }  

        // similarity threshold for data association 
        if (not this->nh_.getParam(this->ns_ + "/frame_skip", this->skipFrame_)){
            this->skipFrame_ = 5;
            std::cout << this->hint_ << ": No skip frame parameter found. Use default: 5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The frames skiped in classification when comparing two point cloud is set to: " << this->skipFrame_ << std::endl;
        }  

        // velocity threshold for dynamic classification
        if (not this->nh_.getParam(this->ns_ + "/dynamic_velocity_threshold", this->dynaVelThresh_)){
            this->dynaVelThresh_ = 0.35;
            std::cout << this->hint_ << ": No dynamic velocity threshold parameter found. Use default: 0.35." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The velocity threshold for dynamic classification is set to: " << this->dynaVelThresh_ << std::endl;
        }  

        // voting threshold for dynamic classification
        if (not this->nh_.getParam(this->ns_ + "/dynamic_voting_threshold", this->dynaVoteThresh_)){
            this->dynaVoteThresh_ = 0.8;
            std::cout << this->hint_ << ": No dynamic velocity threshold parameter found. Use default: 0.8." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The voting threshold for dynamic classification is set to: " << this->dynaVoteThresh_ << std::endl;
        }  

        // if the percentage of skipped points(because of being out of previous FOV) are higher than this, it will not be voted as dynamic
        if (not this->nh_.getParam(this->ns_ + "/maximum_skip_ratio", this->maxSkipRatio_)){
            this->maxSkipRatio_ = 0.5;
            std::cout << this->hint_ << ": No maximum_skip_ratio parameter found. Use default: 0.5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The the upper limit of points skipping in classification is set to: " << this->maxSkipRatio_ << std::endl;
        }  

        // History threshold for fixing box size
        if (not this->nh_.getParam(this->ns_ + "/fix_size_history_threshold", this->fixSizeHistThresh_)){
            this->fixSizeHistThresh_ = 10;
            std::cout << this->hint_ << ": No history threshold for fixing size parameter found. Use default: 10." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": History threshold for fixing size parameter is set to: " << this->fixSizeHistThresh_ << std::endl;
        }  

        // Dimension threshold for fixing box size
        if (not this->nh_.getParam(this->ns_ + "/fix_size_dimension_threshold", this->fixSizeDimThresh_)){
            this->fixSizeDimThresh_ = 0.4;
            std::cout << this->hint_ << ": No dimension threshold for fixing size parameter found. Use default: 0.4." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Dimension threshold for fixing size parameter is set to: " << this->fixSizeDimThresh_ << std::endl;
        } 

        // covariance for Kalman Filter
        if (not this->nh_.getParam(this->ns_ + "/e_p", this->eP_)){
            this->eP_ = 0.5;
            std::cout << this->hint_ << ": No covariance parameter found. Use default: 0.5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The covariance for kalman filter is set to: " << this->eP_ << std::endl;
        }  

        // noise for prediction for position in Kalman Filter
        if (not this->nh_.getParam(this->ns_ + "/e_q_pos", this->eQPos_)){
            this->eQPos_ = 0.5;
            std::cout << this->hint_ << ": No motion model uncertainty matrix for position parameter found. Use default: 0.5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The noise for prediction for position in Kalman Filter is set to: " << this->eQPos_ << std::endl;
        }  

        // noise for prediction for velocity in Kalman Filter
        if (not this->nh_.getParam(this->ns_ + "/e_q_vel", this->eQVel_)){
            this->eQVel_ = 0.5;
            std::cout << this->hint_ << ": No motion model uncertainty matrix for velocity parameter found. Use default: 0.5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The noise for prediction for velocity in Kalman Filter is set to: " << this->eQVel_ << std::endl;
        } 

        // noise for prediction in Kalman Filter
        if (not this->nh_.getParam(this->ns_ + "/e_q_acc", this->eQAcc_)){
            this->eQAcc_ = 0.5;
            std::cout << this->hint_ << ": No motion model uncertainty matrix for acceleration parameter found. Use default: 0.5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The noise for prediction for acceleration in Kalman Filter is set to: " << this->eQAcc_ << std::endl;
        } 

        // noise for measurement for position in Kalman Filter
        if (not this->nh_.getParam(this->ns_ + "/e_r_pos", this->eRPos_)){
            this->eRPos_ = 0.5;
            std::cout << this->hint_ << ": No measuremnt uncertainty matrix for position parameter found. Use default: 0.5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The noise for measurement for position in Kalman Filter is set to: " << this->eRPos_ << std::endl;
        }  

        // noise for prediction for velocity in Kalman Filter
        if (not this->nh_.getParam(this->ns_ + "/e_r_vel", this->eRVel_)){
            this->eRVel_ = 0.5;
            std::cout << this->hint_ << ": No measuremnt uncertainty matrix for velocity parameter found. Use default: 0.5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The noise for measurement for velocity in Kalman Filter is set to: " << this->eRVel_ << std::endl;
        } 

        // noise for prediction in Kalman Filter
        if (not this->nh_.getParam(this->ns_ + "/e_r_acc", this->eRAcc_)){
            this->eRAcc_ = 0.5;
            std::cout << this->hint_ << ": No measurement uncertainty matrix for acceleration parameter found. Use default: 0.5." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": The noise for measuremnt for acceleration in Kalman Filter is set to: " << this->eRAcc_ << std::endl;
        } 

        // num of frames used in KF for observation
        if (not this->nh_.getParam(this->ns_ + "/kalman_filter_averaging_frames", this->kfAvgFrames_)){
            this->kfAvgFrames_ = 10;
            std::cout << this->hint_ << ": No number of frames used in KF for observation parameter found. Use default: 10." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Number of frames used in KF for observation is set to: " << this->kfAvgFrames_ << std::endl;
        } 

        // frames to froce dynamic
        if (not this->nh_.getParam(this->ns_ + "/frames_force_dynamic", this->forceDynaFrames_)){
            this->forceDynaFrames_ = 20;
            std::cout << this->hint_ << ": No range of searching dynamic obstacles in box history found. Use default: 20." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Range of searching dynamic obstacles in box history is set to: " << this->forceDynaFrames_ << std::endl;
        }  

        if (not this->nh_.getParam(this->ns_ + "/frames_force_dynamic_check_range", this->forceDynaCheckRange_)){
            this->forceDynaCheckRange_ = 30;
            std::cout << this->hint_ << ": No threshold for forcing dynamic obstacles found. Use default: 30." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Threshold for forcing dynamic obstacles is set to: " << this->forceDynaCheckRange_ << std::endl;
        }  

        // dynamic consistency check
        if (not this->nh_.getParam(this->ns_ + "/dynamic_consistency_threshold", this->dynamicConsistThresh_)){
            this->dynamicConsistThresh_ = 3;
            std::cout << this->hint_ << ": No threshold for dynamic-consistency check found. Use default: 3." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Threshold for dynamic consistency check is set to: " << this->dynamicConsistThresh_ << std::endl;
        }  

        if ( this->histSize_ < this->forceDynaCheckRange_+1){
            ROS_ERROR("history length is too short to perform force-dynamic");
        }

        // constrain target object size
        if (not this->nh_.getParam(this->ns_ + "/constrain_size", this->constrainSize_)){
            this->constrainSize_ = false;
            std::cout << this->hint_ << ": No target object constrain size param found. Use default: false." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Target object constrain is set to: " << this->constrainSize_ << std::endl;
        }  

        // object target sizes
        std::vector<double> targetObjectSizeTemp;
        if (not this->nh_.getParam(this->ns_ + "/target_object_size", targetObjectSizeTemp)){
            std::cout << this->hint_ << ": No target object size found. Do not apply target object size." << std::endl;
        }
        else{
            for (size_t i=0; i<targetObjectSizeTemp.size(); i+=3){
                Eigen::Vector3d targetSize (targetObjectSizeTemp[i+0], targetObjectSizeTemp[i+1], targetObjectSizeTemp[i+2]);
                this->targetObjectSize_.push_back(targetSize);
                std::cout << this->hint_ << ": target object size is set to: [" << targetObjectSizeTemp[i+0]  << ", " << targetObjectSizeTemp[i+1] << ", " <<  targetObjectSizeTemp[i+2] << "]." << std::endl;
            }
            
        }

        // service server
        this->getDynamicObstacleServer_ = this->nh_.advertiseService(this->ns_ + "/get_dynamic_obstacles", &dynamicDetector::getDynamicObstacles, this);
        this->newDetectFlag_ = false;
        
        // 初始化球体位置接收标志
        this->ballPoseReceived_ = false;

        // 添加球体检测源选择参数
        if (not this->nh_.getParam(this->ns_ + "/ball_detection_source", this->ballDetectionSource_)){
            this->ballDetectionSource_ = "auto";
            std::cout << this->hint_ << ": No ball detection source parameter found. Use default: auto." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Ball detection source is set to: " << this->ballDetectionSource_ << std::endl;
        }

        // 添加融合控制参数
        if (not this->nh_.getParam(this->ns_ + "/enable_fusion", this->enableFusion_)){
            this->enableFusion_ = true;
            std::cout << this->hint_ << ": No fusion enable parameter found. Use default: true (fusion enabled)." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Fusion is set to: " << (this->enableFusion_ ? "enabled" : "disabled") << std::endl;
        }

        // 恒速KF对比实验参数
        if (not this->nh_.getParam(this->ns_ + "/enable_velocity_kf_comparison", this->enableVelKfComparison_)){
            this->enableVelKfComparison_ = false;
            std::cout << this->hint_ << ": No enable_velocity_kf_comparison parameter found. Use default: false." << std::endl;
        }
        else{
            std::cout << this->hint_ << ": Velocity KF comparison is set to: " << (this->enableVelKfComparison_ ? "enabled" : "disabled") << std::endl;
        }
    }

    void dynamicDetector::registerPub(){
        image_transport::ImageTransport it(this->nh_);
        // uv detector depth map pub
        this->uvDepthMapPub_ = it.advertise(this->ns_ + "/detected_depth_map", 1);

        // uv detector u depth map pub
        this->uDepthMapPub_ = it.advertise(this->ns_ + "/detected_u_depth_map", 1);

        // uv detector bird view pub
        this->uvBirdViewPub_ = it.advertise(this->ns_ + "/bird_view", 1);

        // Yolo 2D bounding box on depth map pub
        this->detectedAlignedDepthImgPub_ = it.advertise(this->ns_ + "/detected_aligned_depth_map_yolo", 1);

        // color 2D bounding boxes pub
        this->detectedColorImgPub_ = it.advertise(this->ns_ + "/detected_color_image", 1);

        // uv detector bounding box pub
        this->uvBBoxesPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/uv_bboxes", 10);

        // dynamic pointcloud pub
        this->dynamicPointsPub_ = this->nh_.advertise<sensor_msgs::PointCloud2>(this->ns_ + "/dynamic_point_cloud", 10);

        // filtered pointcloud pub
        this->filteredPointsPub_ = this->nh_.advertise<sensor_msgs::PointCloud2>(this->ns_ + "/filtered_depth_cloud", 10);

        // DBSCAN bounding box pub
        this->dbBBoxesPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/dbscan_bboxes", 10);

        // yolo bounding box pub
        this->yoloBBoxesPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/yolo_3d_bboxes", 10);

        // filtered bounding box pub
        this->filteredBBoxesPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/filtered_bboxes", 10);

        // tracked bounding box pub
        this->trackedBBoxesPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/tracked_bboxes", 10);

        // dynamic bounding box pub
        this->dynamicBBoxesPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/dynamic_bboxes", 10);

        // history trajectory pub
        this->historyTrajPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/history_trajectories", 10);

        // velocity visualization pub
        this->velVisPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/velocity_visualizaton", 10);

        // dynamic position pub (for dynamic obstacle center positions)
        this->dynamicPositionPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/dynamic_positions", 10);

        // states pub (for dynamic obstacle states)
        this->statesPub_ = this->nh_.advertise<obj_state_msgs::ObjectsStates>(this->ns_ + "/states", 10);

        // states markers pub (for states visualization)
        this->statesMarkersPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/states_markers", 10);

        // 恒速KF对比实验发布器
        if (this->enableVelKfComparison_) {
            this->dynamicBBoxesVelPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/dynamic_bboxes_vel", 10);
            this->dynamicPositionVelPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/dynamic_positions_vel", 10);
            this->statesVelPub_ = this->nh_.advertise<obj_state_msgs::ObjectsStates>(this->ns_ + "/states_vel", 10);
            this->statesMarkersVelPub_ = this->nh_.advertise<visualization_msgs::MarkerArray>(this->ns_ + "/states_markers_vel", 10);
            std::cout << this->hint_ << ": Velocity KF comparison publishers registered." << std::endl;
        }
    }   

    void dynamicDetector::registerCallback(){
        // depth pose callback
        this->depthSub_.reset(new message_filters::Subscriber<sensor_msgs::Image>(this->nh_, this->depthTopicName_, 50));
        if (this->localizationMode_ == 0){
            this->poseSub_.reset(new message_filters::Subscriber<geometry_msgs::PoseStamped>(this->nh_, this->poseTopicName_, 25));
            this->depthPoseSync_.reset(new message_filters::Synchronizer<depthPoseSync>(depthPoseSync(100), *this->depthSub_, *this->poseSub_));
            this->depthPoseSync_->registerCallback(boost::bind(&dynamicDetector::depthPoseCB, this, _1, _2));
        }
        else if (this->localizationMode_ == 1){
            this->odomSub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(this->nh_, this->odomTopicName_, 25));
            this->depthOdomSync_.reset(new message_filters::Synchronizer<depthOdomSync>(depthOdomSync(100), *this->depthSub_, *this->odomSub_));
            this->depthOdomSync_->registerCallback(boost::bind(&dynamicDetector::depthOdomCB, this, _1, _2));
        }
        else{
            ROS_ERROR("[dynamicDetector]: Invalid localization mode!");
            exit(0);
        }

        // aligned depth subscriber
        this->alignedDepthSub_ = this->nh_.subscribe(this->alignedDepthTopicName_, 10, &dynamicDetector::alignedDepthCB, this);

        // color image subscriber
        this->colorImgSub_ = this->nh_.subscribe(this->colorImgTopicName_, 10, &dynamicDetector::colorImgCB, this);

        // yolo detection results subscriber
        this->yoloDetectionSub_ = this->nh_.subscribe("yolo_detector/detected_bounding_boxes", 10, &dynamicDetector::yoloDetectionCB, this);

        // 添加球体位置订阅者
        this->ballPoseSub_ = this->nh_.subscribe("/ball_pose_tracking", 10, &dynamicDetector::ballPoseCB, this);

        // 添加检测状态订阅者
        this->detectionStatusSub_ = this->nh_.subscribe("/detection_status", 10, &dynamicDetector::detectionStatusCB, this);

        // detection timer
        this->detectionTimer_ = this->nh_.createTimer(ros::Duration(this->dt_), &dynamicDetector::detectionCB, this);

        // tracking timer
        this->trackingTimer_ = this->nh_.createTimer(ros::Duration(this->dt_), &dynamicDetector::trackingCB, this);

        // classification timer
        this->classificationTimer_ = this->nh_.createTimer(ros::Duration(this->dt_), &dynamicDetector::classificationCB, this);
    
        // visualization timer
        this->visTimer_ = this->nh_.createTimer(ros::Duration(this->dt_), &dynamicDetector::visCB, this);
        
		// get dynamic obstacle service
		this->getDynamicObstacleServer_ = this->nh_.advertiseService("onboard_detector/getDynamicObstacles", &dynamicDetector::getDynamicObstacles, this);
    }

    bool dynamicDetector::getDynamicObstacles(onboard_detector::GetDynamicObstacles::Request& req, 
                                              onboard_detector::GetDynamicObstacles::Response& res) {
        // Get the current robot position
        Eigen::Vector3d currPos = Eigen::Vector3d (req.current_position.x, req.current_position.y, req.current_position.z);

        // Vector to store obstacles along with their distances
        std::vector<std::pair<double, onboardDetector::box3D>> obstaclesWithDistances;

        // Go through all obstacles and calculate distances
        for (const onboardDetector::box3D& bbox : this->dynamicBBoxes_) {
            Eigen::Vector3d obsPos(bbox.x, bbox.y, bbox.z);
            Eigen::Vector3d diff = currPos - obsPos;
            diff(2) = 0.;
            double distance = diff.norm();
            if (distance <= req.range) {
                obstaclesWithDistances.push_back(std::make_pair(distance, bbox));
            }
        }

        // Sort obstacles by distance in ascending order
        std::sort(obstaclesWithDistances.begin(), obstaclesWithDistances.end(), 
                [](const std::pair<double, onboardDetector::box3D>& a, const std::pair<double, onboardDetector::box3D>& b) {
                    return a.first < b.first;
                });

        // Push sorted obstacles into the response
        for (const auto& item : obstaclesWithDistances) {
            const onboardDetector::box3D& bbox = item.second;

            geometry_msgs::Vector3 pos;
            geometry_msgs::Vector3 vel;
            geometry_msgs::Vector3 size;

            pos.x = bbox.x;
            pos.y = bbox.y;
            pos.z = bbox.z;

            vel.x = bbox.Vx;
            vel.y = bbox.Vy;
            vel.z = 0.;

            size.x = bbox.x_width;
            size.y = bbox.y_width;
            size.z = bbox.z_width;

            res.position.push_back(pos);
            res.velocity.push_back(vel);
            res.size.push_back(size);
        }

        return true;
    }

    void dynamicDetector::depthPoseCB(const sensor_msgs::ImageConstPtr& img, const geometry_msgs::PoseStampedConstPtr& pose){
        // store current depth image
        cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(img, img->encoding);
        if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1){
            (imgPtr->image).convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
        }
        imgPtr->image.copyTo(this->depthImage_);

        // store current position and orientation (camera)
        Eigen::Matrix4d camPoseMatrix, camPoseColorMatrix;
        this->getCameraPose(pose, camPoseMatrix, camPoseColorMatrix);

        this->position_(0) = camPoseMatrix(0, 3);
        this->position_(1) = camPoseMatrix(1, 3);
        this->position_(2) = camPoseMatrix(2, 3);
        this->orientation_ = camPoseMatrix.block<3, 3>(0, 0);

        this->positionColor_(0) = camPoseColorMatrix(0, 3);
        this->positionColor_(1) = camPoseColorMatrix(1, 3);
        this->positionColor_(2) = camPoseColorMatrix(2, 3);
        this->orientationColor_ = camPoseColorMatrix.block<3, 3>(0, 0);
    }

    void dynamicDetector::depthOdomCB(const sensor_msgs::ImageConstPtr& img, const nav_msgs::OdometryConstPtr& odom){
        // store current depth image
        cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(img, img->encoding);
        if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1){
            (imgPtr->image).convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
        }
        imgPtr->image.copyTo(this->depthImage_);

        // store current position and orientation (camera)
        Eigen::Matrix4d camPoseMatrix, camPoseColorMatrix;
        this->getCameraPose(odom, camPoseMatrix, camPoseColorMatrix);

        this->position_(0) = camPoseMatrix(0, 3);
        this->position_(1) = camPoseMatrix(1, 3);
        this->position_(2) = camPoseMatrix(2, 3);
        this->orientation_ = camPoseMatrix.block<3, 3>(0, 0);

        this->positionColor_(0) = camPoseColorMatrix(0, 3);
        this->positionColor_(1) = camPoseColorMatrix(1, 3);
        this->positionColor_(2) = camPoseColorMatrix(2, 3);
        this->orientationColor_ = camPoseColorMatrix.block<3, 3>(0, 0);
    }

    void dynamicDetector::alignedDepthCB(const sensor_msgs::ImageConstPtr& img){
        cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(img, img->encoding);
        if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1){
            (imgPtr->image).convertTo(imgPtr->image, CV_16UC1, this->depthScale_);
        }
        
        // 检查深度图像是否有效
        if (imgPtr->image.empty()) {
            ROS_WARN("Received depth image is empty");
            return;
        }
        
        // 分析深度图像质量
        double min, max;
        int nonZeroCount = cv::countNonZero(imgPtr->image);
        double totalPixels = imgPtr->image.rows * imgPtr->image.cols;
        double validPixelRatio = nonZeroCount / totalPixels;
        
        cv::minMaxIdx(imgPtr->image, &min, &max);
        
        // 如果有效像素比例太低，记录警告
        if (validPixelRatio < 0.3) {
            ROS_WARN("Poor depth image quality: valid pixel ratio = %.2f%%", validPixelRatio * 100);
        }
        
        // 记录深度范围信息
        ROS_DEBUG("Depth image range: min = %.2f, max = %.2f, valid pixel ratio = %.2f%%", 
                  min / this->depthScale_, max / this->depthScale_, validPixelRatio * 100);
        
        // 保存原始深度图像
        imgPtr->image.copyTo(this->alignedDepthImage_);

        // 创建可视化用的彩色深度图
        cv::Mat depthNormalized;
        imgPtr->image.copyTo(depthNormalized);
        cv::minMaxIdx(depthNormalized, &min, &max);
        
        // 确保max不为0，避免除以0错误
        if (max <= 0) {
            ROS_WARN("Abnormal depth image maximum value: %.2f", max);
            max = 1.0;  // 设置默认值避免除0错误
        }
        
        cv::convertScaleAbs(depthNormalized, depthNormalized, 255. / max);
        depthNormalized.convertTo(depthNormalized, CV_8UC1);
        cv::applyColorMap(depthNormalized, depthNormalized, cv::COLORMAP_BONE);
        this->detectedAlignedDepthImg_ = depthNormalized;
    }

    void dynamicDetector::yoloDetectionCB(const vision_msgs::Detection2DArrayConstPtr& detections){
        this->yoloDetectionResults_ = *detections;
    }

    void dynamicDetector::colorImgCB(const sensor_msgs::ImageConstPtr& img){
        cv_bridge::CvImagePtr imgPtr = cv_bridge::toCvCopy(img, img->encoding);
        imgPtr->image.copyTo(this->detectedColorImage_);
    }

    void dynamicDetector::detectionCB(const ros::TimerEvent&){
        this->dbscanDetect();     // DBSCAN点云聚类检测
        this->uvDetect();         // UV检测器检测
        this->yoloDetectionTo3D(); // YOLO 2D检测转3D
        this->filterBBoxes();     // 检测结果融合
        this->newDetectFlag_ = true;
    }

    void dynamicDetector::trackingCB(const ros::TimerEvent&){
        // data association thread
        std::vector<int> bestMatch; // for each current detection, which index of previous obstacle match
        std::vector<int> boxOOR; // whether the box in hist is detected in this time step
        this->boxAssociation(bestMatch, boxOOR);
        // kalman filter tracking (恒加速模型 - 原始)
        if (bestMatch.size() or boxOOR.size()){
            this->kalmanFilterAndUpdateHist(bestMatch, boxOOR);
            
            // 恒速KF对比实验：并行执行恒速卡尔曼滤波
            if (this->enableVelKfComparison_) {
                this->kalmanFilterAndUpdateHistVel(bestMatch, boxOOR);
            }
        }
        else {
            this->boxHist_.clear();
            this->pcHist_.clear();
            
            // 恒速KF对比实验：同步清除恒速KF历史
            if (this->enableVelKfComparison_) {
                this->boxHistVel_.clear();
                this->filtersVel_.clear();
            }
        }
    }

    void dynamicDetector::classificationCB(const ros::TimerEvent&){
        // Identification thread
        std::vector<onboardDetector::box3D> dynamicBBoxesTemp;

        // Iterate through all pointcloud/bounding boxes history (note that yolo's pointclouds are dummy pointcloud (empty))
        // NOTE: There are 3 cases which we don't need to perform dynamic obstacle identification.
        // cout << "======================" << endl;
        for (size_t i=0; i<this->pcHist_.size() ; ++i){
            // ===================================================================================
            // CASE 0: predicted dynamic obstacle
            if (this->boxHist_[i][0].is_estimated){
                onboardDetector::box3D estimatedBBox;
                this->getEstimateBox(this->boxHist_[i], estimatedBBox);
                if (this->constrainSize_){
                    bool findMatch = false;
                    for (Eigen::Vector3d targetSize : this->targetObjectSize_){
                        double xdiff = std::abs(this->boxHist_[i][0].x_width - targetSize(0));
                        double ydiff = std::abs(this->boxHist_[i][0].y_width - targetSize(1));
                        double zdiff = std::abs(this->boxHist_[i][0].z_width - targetSize(2)); 
                        if (xdiff < 0.8 and ydiff < 0.8 and zdiff < 1.0){
                            findMatch = true;
                        }
                    }
                    if (findMatch){
                        dynamicBBoxesTemp.push_back(estimatedBBox);
                    }
                }
                else{
                    dynamicBBoxesTemp.push_back(estimatedBBox);
                }
                
                continue; 
            }

            // ===================================================================================
            // CASE I: yolo recognized as dynamic dynamic obstacle
            // cout << "box: " << i <<  "x y z: " << this->boxHist_[i][0].x << " " << this->boxHist_[i][0].y << " " << this->boxHist_[i][0].z << endl;
            // cout << "box is human: " << this->boxHist_[i][0].is_human << endl;
            if (this->boxHist_[i][0].is_human){
                dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);
                continue;
            }
            // ===================================================================================


            // ===================================================================================
            // CASE II: history length is not enough to run classification
            int curFrameGap;
            if (int(this->pcHist_[i].size()) < this->skipFrame_+1){
                curFrameGap = this->pcHist_[i].size() - 1;
            }
            else{
                curFrameGap = this->skipFrame_;
            }
            // ===================================================================================


            // ==================================================================================
            // CASE III: Force Dynamic (if the obstacle is classifed as dynamic for several time steps)
            int dynaFrames = 0;
            if (int(this->boxHist_[i].size()) > this->forceDynaCheckRange_){
                for (int j=1 ; j<this->forceDynaCheckRange_+1 ; ++j){
                    if (this->boxHist_[i][j].is_dynamic){
                        ++dynaFrames;
                    }
                }
            }

            if (dynaFrames >= this->forceDynaFrames_){
                this->boxHist_[i][0].is_dynamic = true;
                dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);
                continue;
            }
            // ===================================================================================

            std::vector<Eigen::Vector3d> currPc = this->pcHist_[i][0];
            std::vector<Eigen::Vector3d> prevPc = this->pcHist_[i][curFrameGap];
            Eigen::Vector3d Vcur(0.,0.,0.); // single point velocity 
            Eigen::Vector3d Vbox(0.,0.,0.); // bounding box velocity 
            Eigen::Vector3d Vkf(0.,0.,0.);  // velocity estimated from kalman filter
            int numPoints = currPc.size(); // it changes within loop
            int votes = 0;

            Vbox(0) = (this->boxHist_[i][0].x - this->boxHist_[i][curFrameGap].x)/(this->dt_*curFrameGap);
            Vbox(1) = (this->boxHist_[i][0].y - this->boxHist_[i][curFrameGap].y)/(this->dt_*curFrameGap);
            Vbox(2) = (this->boxHist_[i][0].z - this->boxHist_[i][curFrameGap].z)/(this->dt_*curFrameGap);
            Vkf(0) = this->boxHist_[i][0].Vx;
            Vkf(1) = this->boxHist_[i][0].Vy;

            // find nearest neighbor
            int numSkip = 0;
            for (size_t j=0 ; j<currPc.size() ; ++j){
                // don't perform classification for points unseen in previous frame
                if (!this->isInFov(this->positionHist_[curFrameGap], this->orientationHist_[curFrameGap], currPc[j])){
                    ++numSkip;
                    --numPoints;
                    continue;
                }

                double minDist = 2;
                Eigen::Vector3d nearestVect;
                for (size_t k=0 ; k<prevPc.size() ; k++){ // find the nearest point in the previous pointcloud
                    double dist = (currPc[j]-prevPc[k]).norm();
                    if (abs(dist) < minDist){
                        minDist = dist;
                        nearestVect = currPc[j]-prevPc[k];
                    }
                }
                Vcur = nearestVect/(this->dt_*curFrameGap); Vcur(2) = 0;
                double velSim = Vcur.dot(Vbox)/(Vcur.norm()*Vbox.norm());

                if (velSim < 0){
                    ++numSkip;
                    --numPoints;
                }
                else{
                    if (Vcur.norm()>this->dynaVelThresh_){
                        ++votes;
                    }
                }
            }
            
            
            // update dynamic boxes
            double voteRatio = (numPoints>0)?double(votes)/double(numPoints):0;
            double velNorm = Vkf.norm();

            // voting and velocity threshold
            // 1. point cloud voting ratio.
            // 2. velocity (from kalman filter) 
            // 3. enough valid point correspondence 
            if (voteRatio>=this->dynaVoteThresh_ && velNorm>=this->dynaVelThresh_ && double(numSkip)/double(numPoints)<this->maxSkipRatio_){
                this->boxHist_[i][0].is_dynamic_candidate = true;
                // dynamic-consistency check
                int dynaConsistCount = 0;
                if (int(this->boxHist_[i].size()) >= this->dynamicConsistThresh_){
                    for (int j=0 ; j<this->dynamicConsistThresh_; ++j){
                        if (this->boxHist_[i][j].is_dynamic_candidate){
                            ++dynaConsistCount;
                        }
                    }
                }            
                if (dynaConsistCount == this->dynamicConsistThresh_){
                    // set as dynamic and push into history
                    this->boxHist_[i][0].is_dynamic = true;
                    dynamicBBoxesTemp.push_back(this->boxHist_[i][0]);    
                }
            }
        }

        // filter the dynamic obstacles based on the target sizes
        if (this->constrainSize_){
            std::vector<onboardDetector::box3D> dynamicBBoxesBeforeConstrain = dynamicBBoxesTemp;
            dynamicBBoxesTemp.clear();

            for (onboardDetector::box3D ob : dynamicBBoxesBeforeConstrain){
                if (not ob.is_estimated){
                    bool findMatch = false;
                    for (Eigen::Vector3d targetSize : this->targetObjectSize_){
                        double xdiff = std::abs(ob.x_width - targetSize(0));
                        double ydiff = std::abs(ob.y_width - targetSize(1));
                        double zdiff = std::abs(ob.z_width - targetSize(2)); 
                        if (xdiff < 0.8 and ydiff < 0.8 and zdiff < 1.0){
                            findMatch = true;
                        }
                    }

                    if (findMatch){
                        dynamicBBoxesTemp.push_back(ob);
                    }
                }
                else{
                    dynamicBBoxesTemp.push_back(ob);
                }
            }
        }

        this->dynamicBBoxes_ = dynamicBBoxesTemp;

        // 添加YOLO检测到的动态边界框
        for (const auto& box : this->yoloDynamicBBoxes_) {
            this->dynamicBBoxes_.push_back(box);
        }
        
        // 清空YOLO动态边界框列表，准备下一次检测
        this->yoloDynamicBBoxes_.clear();

        // 恒速KF对比实验：分类恒速KF跟踪到的动态障碍物
        if (this->enableVelKfComparison_) {
            this->classifyDynamicObstaclesVel();
        }
    }

    void dynamicDetector::visCB(const ros::TimerEvent&){
        this->publishUVImages();
        this->publish3dBox(this->uvBBoxes_, this->uvBBoxesPub_, 0, 1, 0);
        std::vector<Eigen::Vector3d> dynamicPoints;
        this->getDynamicPc(dynamicPoints);
        this->publishPoints(dynamicPoints, this->dynamicPointsPub_);
        this->publishPoints(this->filteredPoints_, this->filteredPointsPub_);
        this->publish3dBox(this->dbBBoxes_, this->dbBBoxesPub_, 1, 0, 0);
        this->publishYoloImages();
        this->publishColorImages();
        if (this->targetDetected_)
            this->publish3dBox(this->yoloBBoxes_, this->yoloBBoxesPub_, 1, 0, 1);
        this->publish3dBox(this->filteredBBoxes_, this->filteredBBoxesPub_, 0, 1, 1);
        this->publish3dBox(this->trackedBBoxes_, this->trackedBBoxesPub_, 1, 1, 0);
        this->publish3dBox(this->dynamicBBoxes_, this->dynamicBBoxesPub_, 0, 0, 1);
        this->publishHistoryTraj();
        this->publishVelVis();
        
        // 发布动态障碍物的中心位置
        visualization_msgs::MarkerArray markerArray;
        
        for (size_t i = 0; i < this->dynamicBBoxes_.size(); ++i) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = "world";
            marker.header.stamp = ros::Time::now();
            marker.ns = "dynamic_positions";
            marker.id = i;
            marker.type = visualization_msgs::Marker::SPHERE;
            marker.action = visualization_msgs::Marker::ADD;
            
            marker.pose.position.x = this->dynamicBBoxes_[i].x;
            marker.pose.position.y = this->dynamicBBoxes_[i].y;
            marker.pose.position.z = this->dynamicBBoxes_[i].z;
            marker.pose.orientation.w = 1.0;
            
            // 设置球体大小
            marker.scale.x = 0.2;
            marker.scale.y = 0.2;
            marker.scale.z = 0.2;
            
            // 设置颜色（绿色）
            marker.color.r = 0.0;
            marker.color.g = 1.0;
            marker.color.b = 0.0;
            marker.color.a = 0.8;
            
            marker.lifetime = ros::Duration(0.1);
            
            markerArray.markers.push_back(marker);
        }
        
        this->dynamicPositionPub_.publish(markerArray);

        // 发布 ObjectsStates 消息 (/states)
        obj_state_msgs::ObjectsStates statesMsg;
        statesMsg.header.stamp = ros::Time::now();
        statesMsg.header.frame_id = "world";

        // 发布 states_markers 可视化
        visualization_msgs::MarkerArray statesMarkerArray;

        for (size_t i = 0; i < this->dynamicBBoxes_.size(); ++i) {
            // 创建 State 消息
            obj_state_msgs::State state;
            state.header.stamp = ros::Time::now();
            state.header.frame_id = "world";

            // 尺寸
            state.size.x = this->dynamicBBoxes_[i].x_width;
            state.size.y = this->dynamicBBoxes_[i].y_width;
            state.size.z = this->dynamicBBoxes_[i].z_width;

            // 位置
            state.position.x = this->dynamicBBoxes_[i].x;
            state.position.y = this->dynamicBBoxes_[i].y;
            state.position.z = this->dynamicBBoxes_[i].z;

            // 速度
            state.velocity.x = this->dynamicBBoxes_[i].Vx;
            state.velocity.y = this->dynamicBBoxes_[i].Vy;
            state.velocity.z = this->dynamicBBoxes_[i].Vz;

            // 加速度
            state.acceleration.x = this->dynamicBBoxes_[i].Ax;
            state.acceleration.y = this->dynamicBBoxes_[i].Ay;
            state.acceleration.z = this->dynamicBBoxes_[i].Az;

            // 位置协方差（暂时设为0）
            state.poscov.x = 0.0;
            state.poscov.y = 0.0;
            state.poscov.z = 0.0;

            statesMsg.states.push_back(state);

            // === 创建可视化 Markers ===
            
            // 1. 球体 Marker 表示障碍物位置
            visualization_msgs::Marker sphereMarker;
            sphereMarker.header = statesMsg.header;
            sphereMarker.ns = "obstacles";
            sphereMarker.id = i * 3;
            sphereMarker.type = visualization_msgs::Marker::SPHERE;
            sphereMarker.action = visualization_msgs::Marker::ADD;

            sphereMarker.pose.position.x = state.position.x;
            sphereMarker.pose.position.y = state.position.y;
            sphereMarker.pose.position.z = state.position.z;
            sphereMarker.pose.orientation.w = 1.0;

            sphereMarker.scale.x = 0.3;
            sphereMarker.scale.y = 0.3;
            sphereMarker.scale.z = 0.3;

            // 红色球体
            sphereMarker.color.r = 1.0;
            sphereMarker.color.g = 0.0;
            sphereMarker.color.b = 0.0;
            sphereMarker.color.a = 0.7;

            sphereMarker.lifetime = ros::Duration(0.5);
            statesMarkerArray.markers.push_back(sphereMarker);

            // 2. 箭头 Marker 表示速度方向
            double velMag = std::sqrt(state.velocity.x * state.velocity.x + 
                                     state.velocity.y * state.velocity.y + 
                                     state.velocity.z * state.velocity.z);
            
            if (velMag > 0.01) {
                visualization_msgs::Marker arrowMarker;
                arrowMarker.header = statesMsg.header;
                arrowMarker.ns = "velocities";
                arrowMarker.id = i * 3 + 1;
                arrowMarker.type = visualization_msgs::Marker::ARROW;
                arrowMarker.action = visualization_msgs::Marker::ADD;

                // 起点
                geometry_msgs::Point startPoint;
                startPoint.x = state.position.x;
                startPoint.y = state.position.y;
                startPoint.z = state.position.z;
                arrowMarker.points.push_back(startPoint);

                // 终点（速度缩放因子 0.5）
                geometry_msgs::Point endPoint;
                endPoint.x = state.position.x + state.velocity.x * 0.5;
                endPoint.y = state.position.y + state.velocity.y * 0.5;
                endPoint.z = state.position.z + state.velocity.z * 0.5;
                arrowMarker.points.push_back(endPoint);

                arrowMarker.scale.x = 0.1;  // 箭头杆宽度
                arrowMarker.scale.y = 0.2;  // 箭头头宽度
                arrowMarker.scale.z = 0.2;  // 箭头头高度

                // 绿色箭头
                arrowMarker.color.r = 0.0;
                arrowMarker.color.g = 1.0;
                arrowMarker.color.b = 0.0;
                arrowMarker.color.a = 0.8;

                arrowMarker.lifetime = ros::Duration(0.5);
                statesMarkerArray.markers.push_back(arrowMarker);

                // 3. 文本 Marker 显示速度大小
                visualization_msgs::Marker textMarker;
                textMarker.header = statesMsg.header;
                textMarker.ns = "velocities_text";
                textMarker.id = i * 3 + 2;
                textMarker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
                textMarker.action = visualization_msgs::Marker::ADD;

                textMarker.pose.position.x = state.position.x;
                textMarker.pose.position.y = state.position.y;
                textMarker.pose.position.z = state.position.z + 0.6;
                textMarker.pose.orientation.w = 1.0;

                textMarker.scale.z = 0.2;

                // 格式化速度文本
                char velText[50];
                snprintf(velText, sizeof(velText), "v=%.2fm/s", velMag);
                textMarker.text = velText;

                // 白色文本
                textMarker.color.r = 1.0;
                textMarker.color.g = 1.0;
                textMarker.color.b = 1.0;
                textMarker.color.a = 1.0;

                textMarker.lifetime = ros::Duration(0.5);
                statesMarkerArray.markers.push_back(textMarker);
            }
        }

        // 发布消息
        this->statesPub_.publish(statesMsg);
        this->statesMarkersPub_.publish(statesMarkerArray);

        // 恒速KF对比实验：发布恒速KF的可视化
        if (this->enableVelKfComparison_) {
            this->publishVelKfVisualization();
        }
    }

    void dynamicDetector::uvDetect(){
        // initialization
        if (this->uvDetector_ == NULL){
            this->uvDetector_.reset(new UVdetector ());
            this->uvDetector_->fx = this->fx_;
            this->uvDetector_->fy = this->fy_;
            this->uvDetector_->px = this->cx_;
            this->uvDetector_->py = this->cy_;
            this->uvDetector_->depthScale_ = this->depthScale_; 
            this->uvDetector_->max_dist = this->raycastMaxLength_ * 1000;
        }

        // detect from depth mapcalBox
        if (not this->depthImage_.empty()){
            this->uvDetector_->depth = this->depthImage_;
            this->uvDetector_->detect();
            this->uvDetector_->extract_3Dbox();

            this->uvDetector_->display_U_map();
            this->uvDetector_->display_bird_view();
            this->uvDetector_->display_depth();

            // transform to the world frame (recalculate the boudning boxes)
            std::vector<onboardDetector::box3D> uvBBoxes;
            this->transformUVBBoxes(uvBBoxes);
            this->uvBBoxes_ = uvBBoxes;
        }
    }

    void dynamicDetector::dbscanDetect(){
        // 1. get pointcloud
        this->projectDepthImage();

        // 2. update pose history
        this->updatePoseHist();

        // 3. filter points
        this->filterPoints(this->projPoints_, this->filteredPoints_);

        // 4. cluster points and get bounding boxes
        this->clusterPointsAndBBoxes(this->filteredPoints_, this->dbBBoxes_, this->pcClusters_, this->pcClusterCenters_, this->pcClusterStds_);
    }

    void dynamicDetector::yoloDetectionTo3D(){
        std::vector<onboardDetector::box3D> yoloBBoxesTemp;
        
        // 根据配置参数决定使用哪种检测源
        if (this->ballDetectionSource_ == "ball_pose") {
            // 仅使用球体位置信息
            if (this->ballPoseReceived_) {
                // 创建球体3D边界框的代码
                onboardDetector::box3D bbox3D;
                
                // 直接使用球体位置创建3D边界框
                bbox3D.x = this->ballPose_.pose.position.x;
                bbox3D.y = this->ballPose_.pose.position.y;
                bbox3D.z = this->ballPose_.pose.position.z;
                
                // 使用固定的网球尺寸
                bbox3D.x_width = 0.2;  // 20厘米
                bbox3D.y_width = 0.2;  // 20厘米
                bbox3D.z_width = 0.2;  // 20厘米
                
                // 初始化速度和加速度为0
                bbox3D.Vx = 0.0;
                bbox3D.Vy = 0.0;
                bbox3D.Vz = 0.0;
                bbox3D.Ax = 0.0;
                bbox3D.Ay = 0.0;
                bbox3D.Az = 0.0;
                
                // 标记为网球
                bbox3D.is_human = false;
                bbox3D.is_dynamic = true;
                bbox3D.fix_size = true;
                
                // 添加到边界框列表
                yoloBBoxesTemp.push_back(bbox3D);
                ROS_INFO_THROTTLE(2.0, "Using ball position for detection, position: [%.2f, %.2f, %.2f]", 
                                 bbox3D.x, bbox3D.y, bbox3D.z);
            }
        } else if (this->ballDetectionSource_ == "yolo") {
            // 仅使用YOLO检测结果
            if (this->targetDetected_ && !this->yoloDetectionResults_.detections.empty()) {
                ROS_INFO_THROTTLE(2.0, "Processing %zu YOLO detections", this->yoloDetectionResults_.detections.size());
                for (size_t i=0; i<this->yoloDetectionResults_.detections.size(); ++i) {
                    onboardDetector::box3D bbox3D;
                    cv::Rect bboxVis;
                    this->getYolo3DBBox(this->yoloDetectionResults_.detections[i], bbox3D, bboxVis);
                    
                    // 只有在边界框有效的情况下才添加到结果列表
                    if (bbox3D.x_width > 0.0 && bbox3D.y_width > 0.0 && bbox3D.z_width > 0.0) {
                        ROS_INFO_THROTTLE(2.0, "Valid YOLO 3D bounding box: [%.2f, %.2f, %.2f] with size [%.2f, %.2f, %.2f]",
                                         bbox3D.x, bbox3D.y, bbox3D.z, bbox3D.x_width, bbox3D.y_width, bbox3D.z_width);
                        yoloBBoxesTemp.push_back(bbox3D);
                    } else {
                        ROS_WARN_THROTTLE(2.0, "Invalid YOLO 3D bounding box detected, skipping");
                    }
                }
            }
            //  else {
            //     if (!this->targetDetected_) {
            //         ROS_INFO_THROTTLE(2.0, "No target detected by YOLO");
            //     } else if (this->yoloDetectionResults_.detections.empty()) {
            //         ROS_INFO_THROTTLE(2.0, "YOLO detections list is empty");
            //     }
            // }
        } else {
            // 自动模式 (默认行为)
            // 如果接收到球体位置信息，则使用它来创建3D边界框
            if (this->ballPoseReceived_) {
                onboardDetector::box3D bbox3D;
                
                // 直接使用球体位置创建3D边界框
                bbox3D.x = this->ballPose_.pose.position.x;
                bbox3D.y = this->ballPose_.pose.position.y;
                bbox3D.z = this->ballPose_.pose.position.z;
                
                // 使用固定的网球尺寸
                bbox3D.x_width = 0.2;  // 20厘米
                bbox3D.y_width = 0.2;  // 20厘米
                bbox3D.z_width = 0.2;  // 20厘米
                
                // 初始化速度和加速度为0
                bbox3D.Vx = 0.0;
                bbox3D.Vy = 0.0;
                bbox3D.Vz = 0.0;
                bbox3D.Ax = 0.0;
                bbox3D.Ay = 0.0;
                bbox3D.Az = 0.0;
                
                // 标记为网球
                bbox3D.is_human = false;
                bbox3D.is_dynamic = true;
                bbox3D.fix_size = true;
                
                // 添加到边界框列表
                yoloBBoxesTemp.push_back(bbox3D);
                ROS_INFO_THROTTLE(2.0, "Auto mode: Using ball position, position: [%.2f, %.2f, %.2f]", 
                                 bbox3D.x, bbox3D.y, bbox3D.z);
            }
            // 否则处理常规YOLO检测结果 - 仅当检测到目标时才处理
            else if (this->targetDetected_ && !this->yoloDetectionResults_.detections.empty()){
                ROS_INFO_THROTTLE(2.0, "Auto mode: Processing %zu YOLO detections", this->yoloDetectionResults_.detections.size());
                for (size_t i=0; i<this->yoloDetectionResults_.detections.size(); ++i){
                    onboardDetector::box3D bbox3D;
                    cv::Rect bboxVis;
                    this->getYolo3DBBox(this->yoloDetectionResults_.detections[i], bbox3D, bboxVis);
                    
                    // 只有在边界框有效的情况下才添加到结果列表
                    if (bbox3D.x_width > 0.0 && bbox3D.y_width > 0.0 && bbox3D.z_width > 0.0) {
                        ROS_INFO_THROTTLE(2.0, "Auto mode: Valid YOLO 3D bounding box: [%.2f, %.2f, %.2f] with size [%.2f, %.2f, %.2f]",
                                        bbox3D.x, bbox3D.y, bbox3D.z, bbox3D.x_width, bbox3D.y_width, bbox3D.z_width);
                        yoloBBoxesTemp.push_back(bbox3D);
                    } else {
                        ROS_WARN_THROTTLE(2.0, "Auto mode: Invalid YOLO 3D bounding box detected, skipping");
                    }
                }
            } else {
                if (!this->targetDetected_) {
                    ROS_INFO_THROTTLE(2.0, "Auto mode: No target detected");
                } else if (this->yoloDetectionResults_.detections.empty()) {
                    ROS_INFO_THROTTLE(2.0, "Auto mode: YOLO detections list is empty");
                }
            }
        }
        
        // ROS_INFO_THROTTLE(2.0, "Generated %zu YOLO 3D bounding boxes", yoloBBoxesTemp.size());
        this->yoloBBoxes_ = yoloBBoxesTemp;
    }

    void dynamicDetector::filterBBoxes(){
        std::vector<onboardDetector::box3D> filteredBBoxesTemp;
        std::vector<std::vector<Eigen::Vector3d>> filteredPcClustersTemp;
        std::vector<Eigen::Vector3d> filteredPcClusterCentersTemp;
        std::vector<Eigen::Vector3d> filteredPcClusterStdsTemp; 
        
        // 根据融合参数决定处理方式
        if (!this->enableFusion_) {
            // 不融合：直接使用 DBSCAN 检测框
            ROS_DEBUG("Fusion disabled: Using DBSCAN bounding boxes directly");
            
            // 确保 DBSCAN 检测框与点云数据大小一致
            if (this->dbBBoxes_.size() != this->pcClusters_.size() ||
                this->dbBBoxes_.size() != this->pcClusterCenters_.size() ||
                this->dbBBoxes_.size() != this->pcClusterStds_.size()) {
                ROS_WARN("Data size mismatch in DBSCAN detection: boxes=%zu, clusters=%zu, centers=%zu, stds=%zu. Resizing to match boxes.",
                        this->dbBBoxes_.size(), this->pcClusters_.size(),
                        this->pcClusterCenters_.size(), this->pcClusterStds_.size());
                
                // 调整大小以匹配 dbBBoxes_
                this->pcClusters_.resize(this->dbBBoxes_.size());
                this->pcClusterCenters_.resize(this->dbBBoxes_.size(), Eigen::Vector3d(0, 0, 0));
                this->pcClusterStds_.resize(this->dbBBoxes_.size(), Eigen::Vector3d(0, 0, 0));
            }
            
            filteredBBoxesTemp = this->dbBBoxes_;
            filteredPcClustersTemp = this->pcClusters_;
            filteredPcClusterCentersTemp = this->pcClusterCenters_;
            filteredPcClusterStdsTemp = this->pcClusterStds_;
        } else {
            // 融合模式：find best IOU match for both uv and dbscan. If they are best for each other, then add to filtered bbox and fuse.
            for (size_t i=0 ; i<this->uvBBoxes_.size(); ++i){
            onboardDetector::box3D uvBBox = this->uvBBoxes_[i];
            double bestIOUForUVBBox, bestIOUForDBBBox;
            int bestMatchForUVBBox = this->getBestOverlapBBox(uvBBox, this->dbBBoxes_, bestIOUForUVBBox);
            if (bestMatchForUVBBox == -1) continue; // no match at all
            onboardDetector::box3D matchedDBBBox = this->dbBBoxes_[bestMatchForUVBBox]; 
            std::vector<Eigen::Vector3d> matchedPcCluster = this->pcClusters_[bestMatchForUVBBox];
            Eigen::Vector3d matchedPcClusterCenter = this->pcClusterCenters_[bestMatchForUVBBox];
            Eigen::Vector3d matchedPcClusterStd = this->pcClusterStds_[bestMatchForUVBBox];
            int bestMatchForDBBBox = this->getBestOverlapBBox(matchedDBBBox, this->uvBBoxes_, bestIOUForDBBBox);

            // if best match is each other and both the IOU is greater than the threshold
            if (bestMatchForDBBBox == int(i) and bestIOUForUVBBox > this->boxIOUThresh_ and bestIOUForDBBBox > this->boxIOUThresh_){
                onboardDetector::box3D bbox;
                
                // take concervative strategy
                double xmax = std::max(uvBBox.x+uvBBox.x_width/2, matchedDBBBox.x+matchedDBBBox.x_width/2);
                double xmin = std::min(uvBBox.x-uvBBox.x_width/2, matchedDBBBox.x-matchedDBBBox.x_width/2);
                double ymax = std::max(uvBBox.y+uvBBox.y_width/2, matchedDBBBox.y+matchedDBBBox.y_width/2);
                double ymin = std::min(uvBBox.y-uvBBox.y_width/2, matchedDBBBox.y-matchedDBBBox.y_width/2);
                double zmax = std::max(uvBBox.z+uvBBox.z_width/2, matchedDBBBox.z+matchedDBBBox.z_width/2);
                double zmin = std::min(uvBBox.z-uvBBox.z_width/2, matchedDBBBox.z-matchedDBBBox.z_width/2);
                bbox.x = (xmin+xmax)/2;
                bbox.y = (ymin+ymax)/2;
                bbox.z = (zmin+zmax)/2;
                bbox.x_width = xmax-xmin;
                bbox.y_width = ymax-ymin;
                bbox.z_width = zmax-zmin;
                bbox.Vx = 0;
                bbox.Vy = 0;

                filteredBBoxesTemp.push_back(bbox);
                filteredPcClustersTemp.push_back(matchedPcCluster);      
                filteredPcClusterCentersTemp.push_back(matchedPcClusterCenter);
                filteredPcClusterStdsTemp.push_back(matchedPcClusterStd);
            }
        }


        // Instead of using YOLO for ensembling, only use YOLO for dynamic object identification
        // For each 2D YOLO detected bounding box, find the best match projected 2D bounding boxes
        if (this->yoloDetectionResults_.detections.size() != 0){
            // Project 2D bbox in color image plane from 3D
            vision_msgs::Detection2DArray filteredDetectionResults;
            for (int j=0; j<int(filteredBBoxesTemp.size()); ++j){
                onboardDetector::box3D bbox = filteredBBoxesTemp[j];

                // 1. transform the bounding boxes into the camera frame
                Eigen::Vector3d centerWorld (bbox.x, bbox.y, bbox.z);
                Eigen::Vector3d sizeWorld (bbox.x_width, bbox.y_width, bbox.z_width);
                Eigen::Vector3d centerCam, sizeCam;
                this->transformBBox(centerWorld, sizeWorld, -this->orientationColor_.inverse() * this->positionColor_, this->orientationColor_.inverse(), centerCam, sizeCam);


                // 2. find the top left and bottom right corner 3D position of the transformed bbox
                Eigen::Vector3d topleft (centerCam(0)-sizeCam(0)/2, centerCam(1)-sizeCam(1)/2, centerCam(2));
                Eigen::Vector3d bottomright (centerCam(0)+sizeCam(0)/2, centerCam(1)+sizeCam(1)/2, centerCam(2));

                // 3. project those two points into the camera image plane
                int tlX = (this->fxC_ * topleft(0) + this->cxC_ * topleft(2)) / topleft(2);
                int tlY = (this->fyC_ * topleft(1) + this->cyC_ * topleft(2)) / topleft(2);
                int brX = (this->fxC_ * bottomright(0) + this->cxC_ * bottomright(2)) / bottomright(2);
                int brY = (this->fyC_ * bottomright(1) + this->cyC_ * bottomright(2)) / bottomright(2);

                vision_msgs::Detection2D result;
                result.bbox.center.x = tlX;
                result.bbox.center.y = tlY;
                result.bbox.size_x = brX - tlX;
                result.bbox.size_y = brY - tlY;
                filteredDetectionResults.detections.push_back(result);

                cv::Rect bboxVis;
                bboxVis.x = tlX;
                bboxVis.y = tlY;
                bboxVis.height = brY - tlY;
                bboxVis.width = brX - tlX;
                cv::rectangle(this->detectedColorImage_, bboxVis, cv::Scalar(0, 255, 0), 5, 8, 0);
            }


            for (int i=0; i<int(this->yoloDetectionResults_.detections.size()); ++i){
                int tlXTarget = int(this->yoloDetectionResults_.detections[i].bbox.center.x);
                int tlYTarget = int(this->yoloDetectionResults_.detections[i].bbox.center.y);
                int brXTarget = tlXTarget + int(this->yoloDetectionResults_.detections[i].bbox.size_x);
                int brYTarget = tlYTarget + int(this->yoloDetectionResults_.detections[i].bbox.size_y);

                cv::Rect bboxVis;
                bboxVis.x = tlXTarget;
                bboxVis.y = tlYTarget;
                bboxVis.height = brYTarget - tlYTarget;
                bboxVis.width = brXTarget - tlXTarget;
                cv::rectangle(this->detectedColorImage_, bboxVis, cv::Scalar(255, 0, 0), 5, 8, 0);

                // Define the text to be added
                std::string text = "dynamic";

                // Define the position for the text (above the bounding box)
                int fontFace = cv::FONT_HERSHEY_SIMPLEX;
                double fontScale = 1.0;
                int thickness = 2;
                int baseline;
                cv::getTextSize(text, fontFace, fontScale, thickness, &baseline);
                cv::Point textOrg(bboxVis.x, bboxVis.y - 10);  // 10 pixels above the bounding box

                // Add the text to the image
                cv::putText(this->detectedColorImage_, text, textOrg, fontFace, fontScale, cv::Scalar(255, 0, 0), thickness, 8);

                double bestIOU = 0.0;
                int bestIdx = -1;
                for (int j=0; j<int(filteredBBoxesTemp.size()); ++j){
                    int tlX = int(filteredDetectionResults.detections[j].bbox.center.x);
                    int tlY = int(filteredDetectionResults.detections[j].bbox.center.y);
                    int brX = tlX + int(filteredDetectionResults.detections[j].bbox.size_x);
                    int brY = tlY + int(filteredDetectionResults.detections[j].bbox.size_y);
                    

                    // check the IOU between yolo and projected bbox
                    double xOverlap = double(std::max(0, std::min(brX, brXTarget) - std::max(tlX, tlXTarget)));
                    double yOverlap = double(std::max(0, std::min(brY, brYTarget) - std::max(tlY, tlYTarget)));
                    double intersection = xOverlap * yOverlap;

                    // Calculate union area
                    double areaBox = double((brX - tlX) * (brY - tlY));
                    double areaBoxTarget = double((brXTarget - tlXTarget) * (brYTarget - tlYTarget));
                    double unionArea = areaBox + areaBoxTarget - intersection;
                    // cout << "box " << j << " unionarea: " << unionArea << " intersection: " << intersection << endl;
                    double IOU = (unionArea == 0) ? 0 : intersection / unionArea;

                    if (IOU > bestIOU){
                        bestIOU = IOU;
                        bestIdx = j;
                    }
                }

                if (bestIOU > 0.5){
                    filteredBBoxesTemp[bestIdx].is_dynamic = true;
                    filteredBBoxesTemp[bestIdx].is_human = true;
                }
                // cout << "i: " << i << " best IOU: " << bestIOU << endl;
            }
        }
        }  // 融合模式的闭合括号

        // for (int i=0; i<int(filteredBBoxesTemp.size()); ++i){
        //     cout << "filterd box i: " << i << " x y z d: " << filteredBBoxesTemp[i].x << " " << filteredBBoxesTemp[i].y 
        //     << " " <<filteredBBoxesTemp[i].z << " " << filteredBBoxesTemp[i].is_human << endl;
        // }
        // cout << "---------------------------------------" << endl;


        // yolo bounding box filter (仅在融合模式下进行)
        if (this->enableFusion_) {
            if (this->yoloBBoxes_.size() != 0){ // if no detected or not using yolo, this will not triggered
                std::vector<onboardDetector::box3D> filteredBBoxesTempCopy = filteredBBoxesTemp;
                std::vector<std::vector<Eigen::Vector3d>> filteredPcClustersTempCopy = filteredPcClustersTemp;
                std::vector<Eigen::Vector3d> filteredPcClusterCentersTempCopy = filteredPcClusterCentersTemp;
                std::vector<Eigen::Vector3d> filteredPcClusterStdsTempCopy = filteredPcClusterStdsTemp;
                std::vector<Eigen::Vector3d> emptyPoints {};
                Eigen::Vector3d emptyPcFeat {0,0,0};
                for (size_t i=0; i<this->yoloBBoxes_.size(); ++i){
                    onboardDetector::box3D yoloBBox = this->yoloBBoxes_[i]; yoloBBox.is_dynamic = true; yoloBBox.is_human = true; // dynamic obstacle detected by yolo
                    Eigen::Vector3d bboxPos (this->yoloBBoxes_[i].x, this->yoloBBoxes_[i].y, this->yoloBBoxes_[i].z);
                    double distanceToCamera = (bboxPos - this->position_).norm();
                    if (distanceToCamera >= this->raycastMaxLength_){
                        continue; // do not use unreliable YOLO resutls which are distance too far from camera
                    }
                    double bestIOUForYoloBBox, bestIOUForFilteredBBox;
                    int bestMatchForYoloBBox = this->getBestOverlapBBox(yoloBBox, filteredBBoxesTemp, bestIOUForYoloBBox);
                    if (bestMatchForYoloBBox == -1){ // no match for yolo bounding boxes with any filtered bbox. 2 reasons: a) distance too far, filtered boxes no detection, b) distance not far but cannot match. Probably Yolo error
                        if (distanceToCamera >= this->yoloOverwriteDistance_){ // a) distance too far, filtered boxes no detection. directly add results
                            filteredBBoxesTempCopy.push_back(yoloBBox); // add yolo bbox because filtered bbox is not able to get detection results at far distance
                            filteredPcClustersTempCopy.push_back(emptyPoints); // no pc need for yolo 
                            filteredPcClusterCentersTempCopy.push_back(emptyPcFeat);
                            filteredPcClusterStdsTempCopy.push_back(emptyPcFeat);
                        }
                        else{ // b) distance not far but cannot match. Probably Yolo error, ignore results
                            // 确保正确初始化
                            yoloBBox.Vx = 0.0;
                            yoloBBox.Vy = 0.0;
                            yoloBBox.Ax = 0.0;
                            yoloBBox.Ay = 0.0;
                            
                            // 添加到YOLO专用动态边界框列表中
                            this->yoloDynamicBBoxes_.push_back(yoloBBox);
                        }
                    }
                    else{ // find best match for yolo bbox
                        onboardDetector::box3D matchedFilteredBBox = filteredBBoxesTemp[bestMatchForYoloBBox];
                        int bestMatchForFilteredBBox = this->getBestOverlapBBox(matchedFilteredBBox, this->yoloBBoxes_, bestIOUForFilteredBBox);
                        // if best match is each other and both the IOU is greater than the threshold
                        if (bestMatchForFilteredBBox == int(i) and bestIOUForYoloBBox > this->boxIOUThresh_ and bestIOUForFilteredBBox > this->boxIOUThresh_){
                            onboardDetector::box3D bbox; bbox.is_dynamic = true; bbox.is_human = true;
                            
                            // take concervative strategy
                            double xmax = std::max(yoloBBox.x+yoloBBox.x_width/2, matchedFilteredBBox.x+matchedFilteredBBox.x_width/2);
                            double xmin = std::min(yoloBBox.x-yoloBBox.x_width/2, matchedFilteredBBox.x-matchedFilteredBBox.x_width/2);
                            double ymax = std::max(yoloBBox.y+yoloBBox.y_width/2, matchedFilteredBBox.y+matchedFilteredBBox.y_width/2);
                            double ymin = std::min(yoloBBox.y-yoloBBox.y_width/2, matchedFilteredBBox.y-matchedFilteredBBox.y_width/2);
                            double zmax = std::max(yoloBBox.z+yoloBBox.z_width/2, matchedFilteredBBox.z+matchedFilteredBBox.z_width/2);
                            double zmin = std::min(yoloBBox.z-yoloBBox.z_width/2, matchedFilteredBBox.z-matchedFilteredBBox.z_width/2);
                            bbox.x = (xmin+xmax)/2;
                            bbox.y = (ymin+ymax)/2;
                            bbox.z = (zmin+zmax)/2;
                            bbox.x_width = xmax-xmin;
                            bbox.y_width = ymax-ymin;
                            bbox.z_width = zmax-zmin;
                            bbox.Vx = 0;
                            bbox.Vy = 0;
                            
                            filteredBBoxesTempCopy[bestMatchForYoloBBox] = bbox; // replace the filtered bbox with the new fused bounding box
                            filteredPcClustersTempCopy[bestMatchForYoloBBox] = emptyPoints;      // since it is yolo based, we dont need pointcloud for classification                     
                            filteredPcClusterCentersTempCopy[bestMatchForYoloBBox] = emptyPcFeat;
                            filteredPcClusterStdsTempCopy[bestMatchForYoloBBox] = emptyPcFeat;
                        }
                    }
                }
                filteredBBoxesTemp = filteredBBoxesTempCopy;
                filteredPcClustersTemp = filteredPcClustersTempCopy;
                filteredPcClusterCentersTemp = filteredPcClusterCentersTempCopy;
                filteredPcClusterStdsTemp = filteredPcClusterStdsTempCopy;
            }
        }

        // 最终一致性检查和修复
        if (filteredBBoxesTemp.size() != filteredPcClustersTemp.size() ||
            filteredBBoxesTemp.size() != filteredPcClusterCentersTemp.size() ||
            filteredBBoxesTemp.size() != filteredPcClusterStdsTemp.size()) {
            ROS_WARN("Final data size mismatch in filterBBoxes: boxes=%zu, clusters=%zu, centers=%zu, stds=%zu. Resizing to match boxes.",
                    filteredBBoxesTemp.size(), filteredPcClustersTemp.size(),
                    filteredPcClusterCentersTemp.size(), filteredPcClusterStdsTemp.size());
            
            // 调整大小以匹配 filteredBBoxesTemp
            filteredPcClustersTemp.resize(filteredBBoxesTemp.size());
            filteredPcClusterCentersTemp.resize(filteredBBoxesTemp.size(), Eigen::Vector3d(0, 0, 0));
            filteredPcClusterStdsTemp.resize(filteredBBoxesTemp.size(), Eigen::Vector3d(0, 0, 0));
        }
        
        this->filteredBBoxes_ = filteredBBoxesTemp;
        this->filteredPcClusters_ = filteredPcClustersTemp;
        this->filteredPcClusterCenters_ = filteredPcClusterCentersTemp;
        this->filteredPcClusterStds_ = filteredPcClusterStdsTemp;
    }

    void dynamicDetector::transformUVBBoxes(std::vector<onboardDetector::box3D>& bboxes){
        bboxes.clear();
        for(size_t i = 0; i < this->uvDetector_->box3Ds.size(); ++i){
            onboardDetector::box3D bbox;
            double x = this->uvDetector_->box3Ds[i].x; 
            double y = this->uvDetector_->box3Ds[i].y;
            double z = this->uvDetector_->box3Ds[i].z;
            double xWidth = this->uvDetector_->box3Ds[i].x_width;
            double yWidth = this->uvDetector_->box3Ds[i].y_width;
            double zWidth = this->uvDetector_->box3Ds[i].z_width;

            Eigen::Vector3d center (x, y, z);
            Eigen::Vector3d size (xWidth, yWidth, zWidth);
            Eigen::Vector3d newCenter, newSize;

            this->transformBBox(center, size, this->position_, this->orientation_, newCenter, newSize);

            // assign values to bounding boxes in the map frame
            bbox.x = newCenter(0);
            bbox.y = newCenter(1);
            bbox.z = newCenter(2);
            bbox.x_width = newSize(0);
            bbox.y_width = newSize(1);
            bbox.z_width = newSize(2);
            bboxes.push_back(bbox);            
        }        
    }

    void dynamicDetector::projectDepthImage(){
        this->projPointsNum_ = 0;

        int cols = this->depthImage_.cols;
        int rows = this->depthImage_.rows;
        uint16_t* rowPtr;

        Eigen::Vector3d currPointCam, currPointMap;
        double depth;
        const double inv_factor = 1.0 / this->depthScale_;
        const double inv_fx = 1.0 / this->fx_;
        const double inv_fy = 1.0 / this->fy_;

        // iterate through each pixel in the depth image
        for (int v=this->depthFilterMargin_; v<rows-this->depthFilterMargin_; v=v+this->skipPixel_){ // row
            rowPtr = this->depthImage_.ptr<uint16_t>(v) + this->depthFilterMargin_;
            for (int u=this->depthFilterMargin_; u<cols-this->depthFilterMargin_; u=u+this->skipPixel_){ // column
                depth = (*rowPtr) * inv_factor;
                
                if (*rowPtr == 0) {
                    depth = this->raycastMaxLength_ + 0.1;
                } else if (depth < this->depthMinValue_) {
                    continue;
                } else if (depth > this->depthMaxValue_) {
                    depth = this->raycastMaxLength_ + 0.1;
                }
                rowPtr =  rowPtr + this->skipPixel_;

                // get 3D point in camera frame
                currPointCam(0) = (u - this->cx_) * depth * inv_fx;
                currPointCam(1) = (v - this->cy_) * depth * inv_fy;
                currPointCam(2) = depth;
                currPointMap = this->orientation_ * currPointCam + this->position_; // transform to map coordinate

                this->projPoints_[this->projPointsNum_] = currPointMap;
                this->pointsDepth_[this->projPointsNum_] = depth;
                this->projPointsNum_ = this->projPointsNum_ + 1;
            }
        } 
    }

    void dynamicDetector::filterPoints(const std::vector<Eigen::Vector3d>& points, std::vector<Eigen::Vector3d>& filteredPoints){
        // currently there is only one filtered (might include more in the future)
        std::vector<Eigen::Vector3d> voxelFilteredPoints;
        this->voxelFilter(points, voxelFilteredPoints);
        filteredPoints = voxelFilteredPoints;
    }


    void dynamicDetector::clusterPointsAndBBoxes(const std::vector<Eigen::Vector3d>& points, std::vector<onboardDetector::box3D>& bboxes, std::vector<std::vector<Eigen::Vector3d>>& pcClusters, std::vector<Eigen::Vector3d>& pcClusterCenters, std::vector<Eigen::Vector3d>& pcClusterStds){
        std::vector<onboardDetector::Point> pointsDB;
        this->eigenToDBPointVec(points, pointsDB, points.size());

        this->dbCluster_.reset(new DBSCAN (this->dbMinPointsCluster_, this->dbEpsilon_, pointsDB));

        // DBSCAN clustering
        this->dbCluster_->run();

        // get the cluster data with bounding boxes
        // iterate through all the clustered points and find number of clusters
        int clusterNum = 0;
        for (size_t i=0; i<this->dbCluster_->m_points.size(); ++i){
            onboardDetector::Point pDB = this->dbCluster_->m_points[i];
            if (pDB.clusterID > clusterNum){
                clusterNum = pDB.clusterID;
            }
        }

        pcClusters.clear();
        pcClusters.resize(clusterNum);
        pcClusterCenters.clear();  // 添加清空
        pcClusterStds.clear();     // 添加清空
        for (size_t i=0; i<this->dbCluster_->m_points.size(); ++i){
            onboardDetector::Point pDB = this->dbCluster_->m_points[i];
            if (pDB.clusterID > 0){
                Eigen::Vector3d p = this->dbPointToEigen(pDB);
                pcClusters[pDB.clusterID-1].push_back(p);
            }            
        }

        for (size_t i=0 ; i<pcClusters.size() ; ++i){
            Eigen::Vector3d pcClusterCenter(0.,0.,0.);
            Eigen::Vector3d pcClusterStd(0.,0.,0.);
            this->calcPcFeat(pcClusters[i], pcClusterCenter, pcClusterStd);
            pcClusterCenters.push_back(pcClusterCenter);
            pcClusterStds.push_back(pcClusterStd);
        }

        // calculate the bounding boxes based on the clusters
        bboxes.clear();
        // bboxes.resize(clusterNum);
        for (size_t i=0; i<pcClusters.size(); ++i){
            onboardDetector::box3D box;

            double xmin = pcClusters[i][0](0);
            double ymin = pcClusters[i][0](1);
            double zmin = pcClusters[i][0](2);
            double xmax = pcClusters[i][0](0);
            double ymax = pcClusters[i][0](1);
            double zmax = pcClusters[i][0](2);
            for (size_t j=0; j<pcClusters[i].size(); ++j){
                xmin = (pcClusters[i][j](0)<xmin)?pcClusters[i][j](0):xmin;
                ymin = (pcClusters[i][j](1)<ymin)?pcClusters[i][j](1):ymin;
                zmin = (pcClusters[i][j](2)<zmin)?pcClusters[i][j](2):zmin;
                xmax = (pcClusters[i][j](0)>xmax)?pcClusters[i][j](0):xmax;
                ymax = (pcClusters[i][j](1)>ymax)?pcClusters[i][j](1):ymax;
                zmax = (pcClusters[i][j](2)>zmax)?pcClusters[i][j](2):zmax;
            }
            box.id = i;

            box.x = (xmax + xmin)/2.0;
            box.y = (ymax + ymin)/2.0;
            box.z = (zmax + zmin)/2.0;
            box.x_width = (xmax - xmin)>0.1?(xmax-xmin):0.1;
            box.y_width = (ymax - ymin)>0.1?(ymax-ymin):0.1;
            box.z_width = (zmax - zmin);
            bboxes.push_back(box);
        }
    }

    void dynamicDetector::voxelFilter(const std::vector<Eigen::Vector3d>& points, std::vector<Eigen::Vector3d>& filteredPoints){
        const double res = 0.1; // resolution of voxel

        int xVoxels = ceil(2*this->localSensorRange_(0)/res); int yVoxels = ceil(2*this->localSensorRange_(1)/res); int zVoxels = ceil(2*this->localSensorRange_(2)/res);
        int totalVoxels = xVoxels * yVoxels * zVoxels;
        // std::vector<bool> voxelOccupancyVec (totalVoxels, false);
        std::vector<int> voxelOccupancyVec (totalVoxels, 0);

        // Iterate through each points in the cloud
        filteredPoints.clear();
        
        for (int i=0; i<this->projPointsNum_; ++i){
            const double depth_epsilon = 0.1;
            if (std::abs(this->pointsDepth_[i] - 1.0) < depth_epsilon) {
                continue;  // 跳过距离为1米的点
            }
            Eigen::Vector3d p = points[i];

            if (this->isInFilterRange(p) and p(2) >= this->groundHeight_ and this->pointsDepth_[i] <= this->raycastMaxLength_){
                // find the corresponding voxel id in the vector and check whether it is occupied
                int pID = this->posToAddress(p, res);

                // add one point
                voxelOccupancyVec[pID] +=1;

                // add only if thresh points are found
                if (voxelOccupancyVec[pID] == this->voxelOccThresh_){
                    filteredPoints.push_back(p);
                }
            }
        }  
    }

    void dynamicDetector::calcPcFeat(const std::vector<Eigen::Vector3d>& pcCluster, Eigen::Vector3d& pcClusterCenter, Eigen::Vector3d& pcClusterStd){
        int numPoints = pcCluster.size();
        
        // center
        for (int i=0 ; i<numPoints ; i++){
            pcClusterCenter(0) += pcCluster[i](0)/numPoints;
            pcClusterCenter(1) += pcCluster[i](1)/numPoints;
            pcClusterCenter(2) += pcCluster[i](2)/numPoints;
        }

        // std
        for (int i=0 ; i<numPoints ; i++){
            pcClusterStd(0) += std::pow(pcCluster[i](0) - pcClusterCenter(0),2);
            pcClusterStd(1) += std::pow(pcCluster[i](1) - pcClusterCenter(1),2);
            pcClusterStd(2) += std::pow(pcCluster[i](2) - pcClusterCenter(2),2);
        }        

        // take square root
        pcClusterStd(0) = std::sqrt(pcClusterStd(0)/numPoints);
        pcClusterStd(1) = std::sqrt(pcClusterStd(1)/numPoints);
        pcClusterStd(2) = std::sqrt(pcClusterStd(2)/numPoints);
    }


    double dynamicDetector::calBoxIOU(const onboardDetector::box3D& box1, const onboardDetector::box3D& box2){
        double box1Volume = box1.x_width * box1.y_width * box1.z_width;
        double box2Volume = box2.x_width * box2.y_width * box2.z_width;

        double l1Y = box1.y+box1.y_width/2-(box2.y-box2.y_width/2);
        double l2Y = box2.y+box2.y_width/2-(box1.y-box1.y_width/2);
        double l1X = box1.x+box1.x_width/2-(box2.x-box2.x_width/2);
        double l2X = box2.x+box2.x_width/2-(box1.x-box1.x_width/2);
        double l1Z = box1.z+box1.z_width/2-(box2.z-box2.z_width/2);
        double l2Z = box2.z+box2.z_width/2-(box1.z-box1.z_width/2);
        double overlapX = std::min( l1X , l2X );
        double overlapY = std::min( l1Y , l2Y );
        double overlapZ = std::min( l1Z , l2Z );
       
        if (std::max(l1X, l2X)<=std::max(box1.x_width,box2.x_width)){ 
            overlapX = std::min(box1.x_width, box2.x_width);
        }
        if (std::max(l1Y, l2Y)<=std::max(box1.y_width,box2.y_width)){ 
            overlapY = std::min(box1.y_width, box2.y_width);
        }
        if (std::max(l1Z, l2Z)<=std::max(box1.z_width,box2.z_width)){ 
            overlapZ = std::min(box1.z_width, box2.z_width);
        }


        double overlapVolume = overlapX * overlapY *  overlapZ;
        double IOU = overlapVolume / (box1Volume+box2Volume-overlapVolume);
        
        // D-IOU
        if (overlapX<=0 || overlapY<=0 ||overlapZ<=0){
            IOU = 0;
        }
        return IOU;
    }

    void dynamicDetector::getYolo3DBBox(const vision_msgs::Detection2D& detection, onboardDetector::box3D& bbox3D, cv::Rect& bboxVis){
        // 初始化bbox3D，避免未初始化导致的问题
        bbox3D.x = 0.0;
        bbox3D.y = 0.0;
        bbox3D.z = 0.0;
        bbox3D.x_width = -1.0;  // 使用负宽度表示无效的边界框
        bbox3D.y_width = -1.0;
        bbox3D.z_width = -1.0;
        bbox3D.Vx = 0.0;
        bbox3D.Vy = 0.0;
        bbox3D.Vz = 0.0;
        bbox3D.Ax = 0.0;
        bbox3D.Ay = 0.0;
        bbox3D.Az = 0.0;
        bbox3D.is_human = false;
        bbox3D.is_dynamic = false;
        bbox3D.is_estimated = false;
        bbox3D.is_dynamic_candidate = false;
        bbox3D.fix_size = false;

        // 初始化bboxVis
        bboxVis = cv::Rect(0, 0, 0, 0);
        
        // 深度图像检查
        if (this->alignedDepthImage_.empty()){
            ROS_WARN("Aligned depth image is empty");
            return;
        }
        
        // 检查深度图像尺寸是否与当前设置匹配
        if (this->alignedDepthImage_.rows != this->imgRows_ || this->alignedDepthImage_.cols != this->imgCols_) {
            ROS_WARN("Depth image size abnormal: %dx%d, expected: %dx%d", 
                   this->alignedDepthImage_.rows, this->alignedDepthImage_.cols, 
                   this->imgRows_, this->imgCols_);
            return;
        }
        
        // 根据检测框大小自动判断目标物体类型
        Eigen::Vector3d objectSize;
        // 网球检测框通常较小，人体检测框通常较大
        int xWidth = int(detection.bbox.size_x);
        int yWidth = int(detection.bbox.size_y);
        
        // 如果检测框较小且接近正方形，则可能是网球
        bool isTennisBall = false;
        if (xWidth < 200 && yWidth < 200 && std::abs(xWidth - yWidth) < 50) {
            // 网球应该接近正方形，且尺寸相对较小
            objectSize = Eigen::Vector3d(0.1, 0.1, 0.1);  // 网球标准尺寸约为10cm
            isTennisBall = true;
        } else {
            // 否则默认为人体
            objectSize = Eigen::Vector3d(0.5, 0.5, 1.8);  // 人体标准尺寸
        }
        
        // 1. 提取2D检测结果
        int centerX = int(detection.bbox.center.x);
        int centerY = int(detection.bbox.center.y);
        int topX = centerX - xWidth/2;  // 计算左上角X坐标
        int topY = centerY - yWidth/2;  // 计算左上角Y坐标
        int x1 = topX;
        int y1 = topY;
        int x2 = topX + xWidth;
        int y2 = topY + yWidth;
        
        // 检查检测框是否在图像范围内
        if (x1 < 0 || y1 < 0 || x2 >= this->imgCols_ || y2 >= this->imgRows_) {
            ROS_WARN("Detection box out of image range: [%d,%d,%d,%d], image size: %dx%d", 
                   x1, y1, x2, y2, this->imgCols_, this->imgRows_);
            // 裁剪检测框使其在图像范围内
            x1 = std::max(0, x1);
            y1 = std::max(0, y1);
            x2 = std::min(this->imgCols_ - 1, x2);
            y2 = std::min(this->imgRows_ - 1, y2);
            
            if (x2 <= x1 || y2 <= y1) {
                ROS_WARN("Detection box invalid after cropping");
                return;
            }
            
            // 更新检测框尺寸
            xWidth = x2 - x1;
            yWidth = y2 - y1;
            centerX = x1 + xWidth/2;
            centerY = y1 + yWidth/2;
        }
        
        // 2. 获取深度估计
        uint16_t* rowPtr;
        double depth;
        const double inv_factor = 1.0 / this->depthScale_;
        double depthMedian = 0.0;
        
        // 设置过滤器范围，确保安全
        int vMin = std::max(y1 + yWidth/4, this->depthFilterMargin_);
        int uMin = std::max(x1 + xWidth/4, this->depthFilterMargin_);
        int vMax = std::min(y2 - yWidth/4, this->imgRows_ - this->depthFilterMargin_);
        int uMax = std::min(x2 - xWidth/4, this->imgCols_ - this->depthFilterMargin_);
        
        // 检查是否有足够的区域获取深度
        if (vMax <= vMin || uMax <= uMin) {
            ROS_WARN("Detection box center area too small for depth calculation: [%d,%d,%d,%d]", uMin, vMin, uMax, vMax);
            // 尝试使用完整检测框
            vMin = std::max(y1, this->depthFilterMargin_);
            uMin = std::max(x1, this->depthFilterMargin_);
            vMax = std::min(y2, this->imgRows_ - this->depthFilterMargin_);
            uMax = std::min(x2, this->imgCols_ - this->depthFilterMargin_);
            
            if (vMax <= vMin || uMax <= uMin) {
                ROS_WARN("Unable to get depth value for detection box");
                return;
            }
        }
        
        // 收集深度值
        std::vector<double> depthValues;
        int validDepthCount = 0;
        
        try {
            // 安全地访问深度图像
            for (int v = vMin; v < vMax; ++v) {
                if (v < 0 || v >= this->alignedDepthImage_.rows) continue;
                
                rowPtr = this->alignedDepthImage_.ptr<uint16_t>(v);
                for (int u = uMin; u < uMax; ++u) {
                    if (u < 0 || u >= this->alignedDepthImage_.cols) continue;
                    
                    depth = rowPtr[u] * inv_factor;
                    if (depth >= this->depthMinValue_ && depth <= this->depthMaxValue_) {
                        depthValues.push_back(depth);
                        validDepthCount++;
                    }
                }
            }
        } catch (const cv::Exception& e) {
            ROS_ERROR("Exception when accessing depth image: %s", e.what());
            return;
        }
        
        // 检查是否找到有效深度值
        if (depthValues.size() == 0) {
            ROS_WARN("No valid depth value found");
            return;
        }
        
        // 统计深度值分布
        ROS_DEBUG("Found %zu valid depth values", depthValues.size());
        
        // 计算深度中位数和滤波
        double MAD = 0.0;
        this->calculateMAD(depthValues, depthMedian, MAD);
        
        // 使用MAD过滤异常值
        std::vector<double> filteredDepths;
        for (double d : depthValues) {
            if (std::abs(d - depthMedian) <= 2.0 * MAD) {
                filteredDepths.push_back(d);
            }
        }
        
        // 只有在过滤后仍有足够的深度值时才使用过滤后的结果
        if (filteredDepths.size() >= 5) {
            // 重新计算中位数
            double filteredMedian, filteredMAD;
            this->calculateMAD(filteredDepths, filteredMedian, filteredMAD);
            depthMedian = filteredMedian;
            
            ROS_DEBUG("After filtering, %zu depth values, median is %.3f m", filteredDepths.size(), depthMedian);
        } else {
            ROS_WARN("Too few filtered depth values (%zu), using original median %.3f m", filteredDepths.size(), depthMedian);
        }
        
        // 3. 将点投影到相机坐标系中的3D空间
        Eigen::Vector3d center;
        center(0) = (centerX - this->cxC_) * depthMedian / this->fxC_;
        center(1) = (centerY - this->cyC_) * depthMedian / this->fyC_;
        center(2) = depthMedian;
        
        // 使用预定义对象尺寸
        Eigen::Vector3d size = objectSize;
        
        // 4. 将3D点转换到世界坐标系
        Eigen::Vector3d newCenter, newSize;
        this->transformBBox(center, size, this->positionColor_, this->orientationColor_, newCenter, newSize);
        
        // 确保边界框的尺寸为正数
        newSize = newSize.cwiseAbs();
        
        // 设置边界框属性
        bbox3D.x = newCenter(0);
        bbox3D.y = newCenter(1);
        bbox3D.z = newCenter(2);
        bbox3D.x_width = newSize(0);
        bbox3D.y_width = newSize(1);
        bbox3D.z_width = newSize(2);
        
        // 检查边界框的有效性
        if (std::isnan(bbox3D.x) || std::isnan(bbox3D.y) || std::isnan(bbox3D.z) ||
            std::isnan(bbox3D.x_width) || std::isnan(bbox3D.y_width) || std::isnan(bbox3D.z_width)) {
            ROS_WARN("Generated bounding box contains NaN values");
            bbox3D.x_width = -1.0;  // 标记为无效
            return;
        }
        
        // 设置其他属性
        bbox3D.is_human = !isTennisBall;
        bbox3D.is_dynamic = true;
        bbox3D.fix_size = true;
        
        // 设置可视化边界框
        bboxVis.x = x1;
        bboxVis.y = y1;
        bboxVis.width = x2 - x1;
        bboxVis.height = y2 - y1;
        
        ROS_DEBUG("Successfully created 3D bounding box for detection: [%.2f, %.2f, %.2f] size: [%.2f, %.2f, %.2f]",
                bbox3D.x, bbox3D.y, bbox3D.z, bbox3D.x_width, bbox3D.y_width, bbox3D.z_width);
    }


    void dynamicDetector::calculateMAD(std::vector<double>& depthValues, double& depthMedian, double& MAD){
        std::sort(depthValues.begin(), depthValues.end());
        int medianIdx = int(depthValues.size()/2);
        depthMedian = depthValues[medianIdx]; // median of all data

        std::vector<double> deviations;
        for (size_t i=0; i<depthValues.size(); ++i){
            deviations.push_back(std::abs(depthValues[i] - depthMedian));
        }
        std::sort(deviations.begin(), deviations.end());
        MAD = deviations[int(deviations.size()/2)];
    }


    void dynamicDetector::boxAssociation(std::vector<int>& bestMatch, std::vector<int> &boxOOR){
        int numObjs = int(this->filteredBBoxes_.size());
        
        if (this->boxHist_.size() == 0){ // initialize new bounding box history if no history exists
            this->boxHist_.resize(numObjs);
            this->pcHist_.resize(numObjs);
            bestMatch.resize(this->filteredBBoxes_.size(), -1); // first detection no match
            for (int i=0 ; i<numObjs ; ++i){
                // initialize history for bbox, pc and KF
                this->boxHist_[i].push_back(this->filteredBBoxes_[i]);
                this->pcHist_[i].push_back(this->filteredPcClusters_[i]);
                MatrixXd states, A, B, H, P, Q, R;       
                this->kalmanFilterMatrixAcc(this->filteredBBoxes_[i], states, A, B, H, P, Q, R);
                onboardDetector::kalman_filter newFilter;
                newFilter.setup(states, A, B, H, P, Q, R);
                this->filters_.push_back(newFilter);
            }
        }
        else{
            // start association only if a new detection is available
            if (this->newDetectFlag_){
                this->boxAssociationHelper(bestMatch, boxOOR);
            }
        }

        this->newDetectFlag_ = false; // the most recent detection has been associated
    }

    void dynamicDetector::boxAssociationHelper(std::vector<int>& bestMatch, std::vector<int> &boxOOR){
        int numObjs = int(this->filteredBBoxes_.size());
        std::vector<onboardDetector::box3D> propedBoxes;
        std::vector<Eigen::VectorXd> propedBoxesFeat;
        std::vector<Eigen::VectorXd> currBoxesFeat;
        bestMatch.resize(numObjs);
        std::deque<std::deque<onboardDetector::box3D>> boxHistTemp; 

        // linear propagation: prediction of previous box in current frame
        this->linearProp(propedBoxes);

        // generate feature
        this->genFeat(propedBoxes, numObjs, propedBoxesFeat, currBoxesFeat);

        // calculate association: find best match
        this->findBestMatch(propedBoxesFeat, currBoxesFeat, propedBoxes, bestMatch);  
        if (this->boxHist_.size()){
            this->getBoxOutofRange(boxOOR, bestMatch);
            int numOORBox = 0;
            for (int i=0; i<int(boxOOR.size());i++){
                if (boxOOR[i]){
                    numOORBox++;
                }
            }
            if (numOORBox){
                this->findBestMatchEstimate(propedBoxesFeat, currBoxesFeat, propedBoxes, bestMatch, boxOOR);
            }
        }
    
    }

    void dynamicDetector::genFeat(const std::vector<onboardDetector::box3D>& propedBoxes, int numObjs, std::vector<Eigen::VectorXd>& propedBoxesFeat, std::vector<Eigen::VectorXd>& currBoxesFeat){
        propedBoxesFeat.resize(propedBoxes.size());
        currBoxesFeat.resize(numObjs);
        this->genFeatHelper(propedBoxesFeat, propedBoxes);
        this->genFeatHelper(currBoxesFeat, this->filteredBBoxes_);
    }

    void dynamicDetector::genFeatHelper(std::vector<Eigen::VectorXd>& features, const std::vector<onboardDetector::box3D>& boxes){ 
        Eigen::VectorXd featureWeights(10); // 3pos + 3size + 1 pc length + 3 pc std
        featureWeights << 2, 2, 2, 1, 1, 1, 0.5, 0.5, 0.5, 0.5;
        for (size_t i=0 ; i<boxes.size() ; i++){
            Eigen::VectorXd feature(10);
            features[i] = feature;
            features[i](0) = (boxes[i].x - this->position_(0)) * featureWeights(0) ;
            features[i](1) = (boxes[i].y - this->position_(1)) * featureWeights(1);
            features[i](2) = (boxes[i].z - this->position_(2)) * featureWeights(2);
            features[i](3) = boxes[i].x_width * featureWeights(3);
            features[i](4) = boxes[i].y_width * featureWeights(4);
            features[i](5) = boxes[i].z_width * featureWeights(5);
            features[i](6) = this->filteredPcClusters_[i].size() * featureWeights(6);
            features[i](7) = this->filteredPcClusterStds_[i](0) * featureWeights(7);
            features[i](8) = this->filteredPcClusterStds_[i](1) * featureWeights(8);
            features[i](9) = this->filteredPcClusterStds_[i](2) * featureWeights(9);
        }
    }

    void dynamicDetector::linearProp(std::vector<onboardDetector::box3D>& propedBoxes){
        onboardDetector::box3D propedBox;
        for (size_t i=0 ; i<this->boxHist_.size() ; i++){
            propedBox = this->boxHist_[i][0];
            propedBox.is_estimated = this->boxHist_[i][0].is_estimated;
            propedBox.x += propedBox.Vx*this->dt_;
            propedBox.y += propedBox.Vy*this->dt_;
            propedBoxes.push_back(propedBox);
        }
    }

    void dynamicDetector::findBestMatch(const std::vector<Eigen::VectorXd>& propedBoxesFeat, const std::vector<Eigen::VectorXd>& currBoxesFeat, const std::vector<onboardDetector::box3D>& propedBoxes, std::vector<int>& bestMatch){
        
        int numObjs = this->filteredBBoxes_.size();
        std::vector<double> bestSims; // best similarity
        bestSims.resize(numObjs);

        for (int i=0 ; i<numObjs ; i++){
            double bestSim = -1.;
            int bestMatchInd = -1;
            for (size_t j=0 ; j<propedBoxes.size() ; j++){
                double sim = propedBoxesFeat[j].dot(currBoxesFeat[i])/(propedBoxesFeat[j].norm()*currBoxesFeat[i].norm());
                if (sim >= bestSim){
                    bestSim = sim;
                    bestSims[i] = sim;
                    bestMatchInd = j;
                }
            }

            double iou = this->calBoxIOU(this->filteredBBoxes_[i], propedBoxes[bestMatchInd]);
            if(!(bestSims[i]>this->simThresh_ && iou)){
                bestSims[i] = 0;
                bestMatch[i] = -1;
            }
            else {
                bestMatch[i] = bestMatchInd;
            }
        }
    }

    void dynamicDetector::findBestMatchEstimate(const std::vector<Eigen::VectorXd>& propedBoxesFeat, const std::vector<Eigen::VectorXd>& currBoxesFeat, const std::vector<onboardDetector::box3D>& propedBoxes, std::vector<int>& bestMatch, std::vector<int>& boxOOR){
        int numObjs = int(this->filteredBBoxes_.size());
        std::vector<double> bestSims; // best similarity
        bestSims.resize(numObjs);

        for (int i=0 ; i<numObjs ; i++){
            if (bestMatch[i] < 0){
                double bestSim = -1.;
                int bestMatchInd = -1;
                for (size_t j=0 ; j<propedBoxes.size() ; j++){
                    if (propedBoxes[j].is_estimated and boxOOR[j]){
                        double sim = propedBoxesFeat[j].dot(currBoxesFeat[i])/(propedBoxesFeat[j].norm()*currBoxesFeat[i].norm());
                        if (sim >= bestSim){
                            bestSim = sim;
                            bestSims[i] = sim;
                            bestMatchInd = j;
                        }
                    }
                }
                double iou = this->calBoxIOU(this->filteredBBoxes_[i], propedBoxes[bestMatchInd]);
                if(!(bestSims[i]>this->simThreshRetrack_ && iou)){
                    bestSims[i] = 0;
                    bestMatch[i] = -1;
                }
                else {
                    boxOOR[bestMatchInd] = 0;
                    bestMatch[i] = bestMatchInd;
                    // cout<<"retrack"<<endl;
                }
            }
        }
    }    
    
    void dynamicDetector::getBoxOutofRange(std::vector<int>& boxOOR, const std::vector<int>&bestMatch){
        if (int(this->boxHist_.size())>0){
            boxOOR.resize(this->boxHist_.size(), 1);
            for (int i=0; i<int(bestMatch.size()); i++){
                if (bestMatch[i]>=0){
                    boxOOR[bestMatch[i]] = 0;
                }
            }
            for (int i=0; i<int(boxOOR.size()); i++){
                if (boxOOR[i] and this->boxHist_[i][0].is_dynamic){
                    // cout<<"dynamic obstacle out of range"<<endl;
                }
                else{
                    boxOOR[i] = 0;
                }
            }
        }     

    }

    int dynamicDetector::getEstimateFrameNum(const std::deque<onboardDetector::box3D> &boxHist){
        int frameNum = 0;
        if (boxHist.size()){
            for (int i=0; i<int(boxHist.size()); i++){
                if (boxHist[i].is_estimated){
                    frameNum++;
                }
                else{
                    break;
                }
            }
        }
        return frameNum;
    }

    void dynamicDetector::getEstimateBox(const std::deque<onboardDetector::box3D> &boxHist, onboardDetector::box3D &estimatedBBox){
        onboardDetector::box3D lastDetect; lastDetect.x = 0; lastDetect.y = 0;
        for (int i=0; i<int(boxHist.size()); i++){
            if (not boxHist[i].is_estimated){
                lastDetect = boxHist[i];
                break;
            }
        }
        estimatedBBox.x = boxHist[0].x - (boxHist[0].x-lastDetect.x)/2;
        estimatedBBox.y = boxHist[0].y - (boxHist[0].y-lastDetect.y)/2;
        estimatedBBox.z = boxHist[0].z;
        estimatedBBox.x_width = std::min(std::abs(boxHist[0].x-lastDetect.x) + boxHist[0].x_width, 1.5 * boxHist[0].x_width);
        estimatedBBox.y_width = std::min(std::abs(boxHist[0].y-lastDetect.y) + boxHist[0].y_width, 1.5 * boxHist[0].y_width);
        estimatedBBox.z_width = boxHist[0].z_width;
        estimatedBBox.is_estimated = true;
    }

    void dynamicDetector::kalmanFilterAndUpdateHist(const std::vector<int>& bestMatch, const std::vector<int> &boxOOR){

        // 添加数据结构一致性检查和修复
        if (this->filteredBBoxes_.size() != this->filteredPcClusters_.size() ||
            this->filteredBBoxes_.size() != this->filteredPcClusterCenters_.size() ||
            this->filteredBBoxes_.size() != this->filteredPcClusterStds_.size()) {
            ROS_WARN("Data size mismatch in kalmanFilterAndUpdateHist: boxes: %zu, clusters: %zu, centers: %zu, stds: %zu. Attempting to fix...",
                    this->filteredBBoxes_.size(), this->filteredPcClusters_.size(),
                    this->filteredPcClusterCenters_.size(), this->filteredPcClusterStds_.size());
            
            // 尝试修复数据大小不一致的问题
            this->filteredPcClusters_.resize(this->filteredBBoxes_.size());
            this->filteredPcClusterCenters_.resize(this->filteredBBoxes_.size(), Eigen::Vector3d(0, 0, 0));
            this->filteredPcClusterStds_.resize(this->filteredBBoxes_.size(), Eigen::Vector3d(0, 0, 0));
            
            ROS_INFO("Data size fixed. New sizes: boxes: %zu, clusters: %zu, centers: %zu, stds: %zu",
                    this->filteredBBoxes_.size(), this->filteredPcClusters_.size(),
                    this->filteredPcClusterCenters_.size(), this->filteredPcClusterStds_.size());
        }

        std::vector<std::deque<onboardDetector::box3D>> boxHistTemp; 
        std::vector<std::deque<std::vector<Eigen::Vector3d>>> pcHistTemp;
        std::vector<onboardDetector::kalman_filter> filtersTemp;
        std::deque<onboardDetector::box3D> newSingleBoxHist;
        std::deque<std::vector<Eigen::Vector3d>> newSinglePcHist; 
        onboardDetector::kalman_filter newFilter;
        std::vector<onboardDetector::box3D> trackedBBoxesTemp;

        newSingleBoxHist.resize(0);
        newSinglePcHist.resize(0);
        int numObjs = this->filteredBBoxes_.size();

        for (int i=0 ; i<numObjs ; i++){
            onboardDetector::box3D newEstimatedBBox; // from kalman filter

            // inheret history. push history one by one
            if (bestMatch[i]>=0){
                boxHistTemp.push_back(this->boxHist_[bestMatch[i]]);
                pcHistTemp.push_back(this->pcHist_[bestMatch[i]]);
                filtersTemp.push_back(this->filters_[bestMatch[i]]);

                // kalman filter to get new state estimation
                onboardDetector::box3D currDetectedBBox = this->filteredBBoxes_[i];

                Eigen::MatrixXd Z;
                this->getKalmanObservationAcc(currDetectedBBox, bestMatch[i], Z);
                filtersTemp.back().estimate(Z, MatrixXd::Zero(6,1));
                
                
                newEstimatedBBox.x = filtersTemp.back().output(0);
                newEstimatedBBox.y = filtersTemp.back().output(1);
                newEstimatedBBox.z = currDetectedBBox.z;
                newEstimatedBBox.Vx = filtersTemp.back().output(2);
                newEstimatedBBox.Vy = filtersTemp.back().output(3);
                newEstimatedBBox.Ax = filtersTemp.back().output(4);
                newEstimatedBBox.Ay = filtersTemp.back().output(5);   
                          

                newEstimatedBBox.x_width = currDetectedBBox.x_width;
                newEstimatedBBox.y_width = currDetectedBBox.y_width;
                newEstimatedBBox.z_width = currDetectedBBox.z_width;
                newEstimatedBBox.is_dynamic = currDetectedBBox.is_dynamic;
                newEstimatedBBox.is_human = currDetectedBBox.is_human;
                newEstimatedBBox.is_estimated = false;
            }
            else{
                boxHistTemp.push_back(newSingleBoxHist);
                pcHistTemp.push_back(newSinglePcHist);

                // create new kalman filter for this object
                onboardDetector::box3D currDetectedBBox = this->filteredBBoxes_[i];
                MatrixXd states, A, B, H, P, Q, R;    
                this->kalmanFilterMatrixAcc(currDetectedBBox, states, A, B, H, P, Q, R);
                
                newFilter.setup(states, A, B, H, P, Q, R);
                filtersTemp.push_back(newFilter);
                newEstimatedBBox = currDetectedBBox;
                
            }

            // pop old data if len of hist > size limit
            if (int(boxHistTemp[i].size()) == this->histSize_){
                boxHistTemp[i].pop_back();
                pcHistTemp[i].pop_back();
            }

            // push new data into history
            boxHistTemp[i].push_front(newEstimatedBBox); 
            pcHistTemp[i].push_front(this->filteredPcClusters_[i]);

            // update new tracked bounding boxes
            trackedBBoxesTemp.push_back(newEstimatedBBox);
        }
        if (boxOOR.size()){
            for (int i=0; i<int(boxOOR.size()); i++){
                onboardDetector::box3D newEstimatedBBox; // from kalman filter 
                if (boxOOR[i] and this->getEstimateFrameNum(this->boxHist_[i]) < min(this->predSize_,this->histSize_-1)){
                    onboardDetector::box3D currDetectedBBox;
                    currDetectedBBox = this->boxHist_[i][0];
                    currDetectedBBox.x += this->dt_* currDetectedBBox.Vx;
                    currDetectedBBox.y += this->dt_* currDetectedBBox.Vy;
                    currDetectedBBox.Vx += this->dt_* currDetectedBBox.Ax;
                    currDetectedBBox.Vy += this->dt_* currDetectedBBox.Ay;

                    boxHistTemp.push_back(this->boxHist_[i]);
                    pcHistTemp.push_back(this->pcHist_[i]);
                    filtersTemp.push_back(this->filters_[i]);

                    Eigen::MatrixXd Z;
                    // 检查filter的观测矩阵H的大小来确定使用哪种模型
                    int filterStateSize = filtersTemp.back().getStateSize();  // 添加此方法到kalman_filter类
                    
                    if (filterStateSize == 6) {  // 加速度模型
                        this->getKalmanObservationAcc(currDetectedBBox, i, Z);
                        filtersTemp.back().estimate(Z, MatrixXd::Zero(6, 1));
                        
                        newEstimatedBBox.x = filtersTemp.back().output(0);
                        newEstimatedBBox.y = filtersTemp.back().output(1);
                        newEstimatedBBox.z = currDetectedBBox.z;
                        newEstimatedBBox.Vx = filtersTemp.back().output(2);
                        newEstimatedBBox.Vy = filtersTemp.back().output(3);
                        newEstimatedBBox.Ax = filtersTemp.back().output(4);
                        newEstimatedBBox.Ay = filtersTemp.back().output(5);
                    } else {  // 速度模型
                        this->getKalmanObservationVel(currDetectedBBox, i, Z);
                        filtersTemp.back().estimate(Z, MatrixXd::Zero(4, 1));
                        
                        newEstimatedBBox.x = filtersTemp.back().output(0);
                        newEstimatedBBox.y = filtersTemp.back().output(1);
                        newEstimatedBBox.z = currDetectedBBox.z;
                        newEstimatedBBox.Vx = filtersTemp.back().output(2);
                        newEstimatedBBox.Vy = filtersTemp.back().output(3);
                        newEstimatedBBox.Ax = currDetectedBBox.Ax;
                        newEstimatedBBox.Ay = currDetectedBBox.Ay;
                    }
                    
                    newEstimatedBBox.x_width = currDetectedBBox.x_width;
                    newEstimatedBBox.y_width = currDetectedBBox.y_width;
                    newEstimatedBBox.z_width = currDetectedBBox.z_width;
                    newEstimatedBBox.is_dynamic = true;
                    newEstimatedBBox.is_human = currDetectedBBox.is_human;
                    newEstimatedBBox.is_estimated = true;
                    newEstimatedBBox.is_dynamic_candidate = true;

                    // pop old data if len of hist > size limit
                    if (int(boxHistTemp.back().size()) == this->histSize_){
                        boxHistTemp.back().pop_back();
                        pcHistTemp.back().pop_back();
                    }

                    // push new data into history
                    boxHistTemp.back().push_front(newEstimatedBBox);
                    pcHistTemp.back().push_front(this->pcHist_[i][0]);
                    trackedBBoxesTemp.push_back(newEstimatedBBox);
                }
            }
        }

        if (boxHistTemp.size()){
            for (size_t i=0; i<trackedBBoxesTemp.size(); ++i){ 
                if (not boxHistTemp[i][0].is_estimated){
                    if (int(boxHistTemp[i].size()) >= this->fixSizeHistThresh_){
                        if ((abs(trackedBBoxesTemp[i].x_width-boxHistTemp[i][1].x_width)/boxHistTemp[i][1].x_width) <= this->fixSizeDimThresh_ &&
                            (abs(trackedBBoxesTemp[i].y_width-boxHistTemp[i][1].y_width)/boxHistTemp[i][1].y_width) <= this->fixSizeDimThresh_&&
                            (abs(trackedBBoxesTemp[i].z_width-boxHistTemp[i][1].z_width)/boxHistTemp[i][1].z_width) <= this->fixSizeDimThresh_){
                            trackedBBoxesTemp[i].x_width = boxHistTemp[i][1].x_width;
                            trackedBBoxesTemp[i].y_width = boxHistTemp[i][1].y_width;
                            trackedBBoxesTemp[i].z_width = boxHistTemp[i][1].z_width;
                            boxHistTemp[i][0].x_width = trackedBBoxesTemp[i].x_width;
                            boxHistTemp[i][0].y_width = trackedBBoxesTemp[i].y_width;
                            boxHistTemp[i][0].z_width = trackedBBoxesTemp[i].z_width;
                        }

                    }
                }
            }
        }
        
        // update history member variable
        this->boxHist_ = boxHistTemp;
        this->pcHist_ = pcHistTemp;
        this->filters_ = filtersTemp;

        // update tracked bounding boxes
        this->trackedBBoxes_=  trackedBBoxesTemp;

    }

    void dynamicDetector::kalmanFilterMatrixVel(const onboardDetector::box3D& currDetectedBBox, MatrixXd& states, MatrixXd& A, MatrixXd& B, MatrixXd& H, MatrixXd& P, MatrixXd& Q, MatrixXd& R){
        states.resize(4,1);
        states(0) = currDetectedBBox.x;
        states(1) = currDetectedBBox.y;
        // init vel and acc to zeros
        states(2) = 0.;
        states(3) = 0.;

        MatrixXd ATemp;
        ATemp.resize(4, 4);
        ATemp <<  0, 0, 1, 0,
                  0, 0, 0, 1,
                  0, 0, 0, 0,
                  0 ,0, 0, 0;
        A = MatrixXd::Identity(4,4) + this->dt_*ATemp;
        B = MatrixXd::Zero(4, 4);
        H = MatrixXd::Identity(4, 4);
        P = MatrixXd::Identity(4, 4) * this->eP_;
        Q = MatrixXd::Identity(4, 4);
        Q(0,0) *= this->eQPos_; Q(1,1) *= this->eQPos_; Q(2,2) *= this->eQVel_; Q(3,3) *= this->eQVel_; 
        R = MatrixXd::Identity(4, 4);
        R(0,0) *= this->eRPos_; R(1,1) *= this->eRPos_; R(2,2) *= this->eRVel_; R(3,3) *= this->eRVel_;

    }

    void dynamicDetector::kalmanFilterMatrixAcc(const onboardDetector::box3D& currDetectedBBox, MatrixXd& states, MatrixXd& A, MatrixXd& B, MatrixXd& H, MatrixXd& P, MatrixXd& Q, MatrixXd& R){
        states.resize(6,1);
        states(0) = currDetectedBBox.x;
        states(1) = currDetectedBBox.y;
        // init vel and acc to zeros
        states(2) = 0.;
        states(3) = 0.;
        states(4) = 0.;
        states(5) = 0.;

        MatrixXd ATemp;
        ATemp.resize(6, 6);

        ATemp <<  1, 0, this->dt_, 0, 0.5*pow(this->dt_, 2), 0,
                  0, 1, 0, this->dt_, 0, 0.5*pow(this->dt_, 2),
                  0, 0, 1, 0, this->dt_, 0,
                  0 ,0, 0, 1, 0, this->dt_,
                  0, 0, 0, 0, 1, 0,
                  0, 0, 0, 0, 0, 1;
        A = ATemp;
        B = MatrixXd::Zero(6, 6);
        H = MatrixXd::Identity(6, 6);
        P = MatrixXd::Identity(6, 6) * this->eP_;
        Q = MatrixXd::Identity(6, 6);
        Q(0,0) *= this->eQPos_; Q(1,1) *= this->eQPos_; Q(2,2) *= this->eQVel_; Q(3,3) *= this->eQVel_; Q(4,4) *= this->eQAcc_; Q(5,5) *= this->eQAcc_;
        R = MatrixXd::Identity(6, 6);
        R(0,0) *= this->eRPos_; R(1,1) *= this->eRPos_; R(2,2) *= this->eRVel_; R(3,3) *= this->eRVel_; R(4,4) *= this->eRAcc_; R(5,5) *= this->eRAcc_;
    }

    void dynamicDetector::getKalmanObservationVel(const onboardDetector::box3D& currDetectedBBox, int bestMatchIdx, MatrixXd& Z){
        // 确保bestMatchIdx是有效的
        if (bestMatchIdx < 0 || bestMatchIdx >= int(this->boxHist_.size())) {
            ROS_ERROR("getKalmanObservationVel: Invalid bestMatchIdx %d, boxHist_ size: %zu", 
                     bestMatchIdx, this->boxHist_.size());
            // 返回默认观测值
            Z.resize(4,1);
            Z(0) = currDetectedBBox.x; 
            Z(1) = currDetectedBBox.y;
            Z(2) = 0.0;
            Z(3) = 0.0;
            return;
        }
        
        Z.resize(4,1);
        Z(0) = currDetectedBBox.x; 
        Z(1) = currDetectedBBox.y;

        // use previous k frame for velocity estimation
        int k = this->kfAvgFrames_;
        int historySize = this->boxHist_[bestMatchIdx].size();
        if (historySize < k){
            k = historySize;
        }
        
        // 确保有足够的历史记录
        if (k <= 0) {
            ROS_WARN("getKalmanObservationVel: Not enough history for velocity estimation");
            Z(2) = 0.0;
            Z(3) = 0.0;
            return;
        }
        
        if (k-1 >= int(this->boxHist_[bestMatchIdx].size())) {
            ROS_ERROR("getKalmanObservationVel: History index out of bounds: k-1=%d, history size=%zu", 
                     k-1, this->boxHist_[bestMatchIdx].size());
            Z(2) = 0.0;
            Z(3) = 0.0;
            return;
        }
        
        onboardDetector::box3D prevMatchBBox = this->boxHist_[bestMatchIdx][k-1];

        Z(2) = (currDetectedBBox.x-prevMatchBBox.x)/(this->dt_*k);
        Z(3) = (currDetectedBBox.y-prevMatchBBox.y)/(this->dt_*k);
    }

    void dynamicDetector::getKalmanObservationAcc(const onboardDetector::box3D& currDetectedBBox, int bestMatchIdx, MatrixXd& Z){
        // 确保bestMatchIdx是有效的
        if (bestMatchIdx < 0 || bestMatchIdx >= int(this->boxHist_.size())) {
            ROS_ERROR("getKalmanObservationAcc: Invalid bestMatchIdx %d, boxHist_ size: %zu", 
                     bestMatchIdx, this->boxHist_.size());
            // 返回默认观测值
            Z.resize(6, 1);
            Z(0) = currDetectedBBox.x;
            Z(1) = currDetectedBBox.y;
            Z(2) = 0.0;
            Z(3) = 0.0;
            Z(4) = 0.0;
            Z(5) = 0.0;
            return;
        }
        
        Z.resize(6, 1);
        Z(0) = currDetectedBBox.x;
        Z(1) = currDetectedBBox.y;

        // use previous k frame for velocity estimation
        int k = this->kfAvgFrames_;
        int historySize = this->boxHist_[bestMatchIdx].size();
        if (historySize < k){
            k = historySize;
        }
        
        // 确保有足够的历史记录
        if (k <= 0) {
            ROS_WARN("getKalmanObservationAcc: Not enough history for velocity estimation");
            Z(2) = 0.0;
            Z(3) = 0.0;
            Z(4) = 0.0;
            Z(5) = 0.0;
            return;
        }
        
        if (k-1 >= int(this->boxHist_[bestMatchIdx].size())) {
            ROS_ERROR("getKalmanObservationAcc: History index out of bounds: k-1=%d, history size=%zu", 
                     k-1, this->boxHist_[bestMatchIdx].size());
            Z(2) = 0.0;
            Z(3) = 0.0;
            Z(4) = 0.0;
            Z(5) = 0.0;
            return;
        }
        
        onboardDetector::box3D prevMatchBBox = this->boxHist_[bestMatchIdx][k-1];

        Z(2) = (currDetectedBBox.x - prevMatchBBox.x)/(this->dt_*k);
        Z(3) = (currDetectedBBox.y - prevMatchBBox.y)/(this->dt_*k);
        Z(4) = (Z(2) - prevMatchBBox.Vx)/(this->dt_*k);
        Z(5) = (Z(3) - prevMatchBBox.Vy)/(this->dt_*k);
    }
 
    void dynamicDetector::getDynamicPc(std::vector<Eigen::Vector3d>& dynamicPc){
        Eigen::Vector3d curPoint;
        for (size_t i=0 ; i<this->filteredPoints_.size() ; ++i){
            curPoint = this->filteredPoints_[i];
            for (size_t j=0; j<this->dynamicBBoxes_.size() ; ++j){
                if (abs(curPoint(0)-this->dynamicBBoxes_[j].x)<=this->dynamicBBoxes_[j].x_width/2 and 
                    abs(curPoint(1)-this->dynamicBBoxes_[j].y)<=this->dynamicBBoxes_[j].y_width/2 and 
                    abs(curPoint(2)-this->dynamicBBoxes_[j].z)<=this->dynamicBBoxes_[j].z_width/2) {
                        dynamicPc.push_back(curPoint);
                        break;
                    }
            }
        }
    } 

    // 添加坐标转换函数
    cv::Rect dynamicDetector::convertBboxToUMap(const cv::Rect& yoloBbox) {
        // 从深度图坐标系转换到U-map坐标系
        // 根据UVdetector类中的参数
        float col_scale = this->uvDetector_->col_scale;
        int row_downsample = this->uvDetector_->row_downsample;
        
        // 获取U-map图像的高度
        int u_map_height = 0;
        if (this->uvDetector_->U_map_show.data) {
            u_map_height = this->uvDetector_->U_map_show.rows;
        } else if (this->uvDetector_->U_map.data) {
            u_map_height = this->uvDetector_->U_map.rows;
        }
        
        // 计算在U-map中的位置
        int u_x = yoloBbox.x * col_scale;
        // 翻转Y轴坐标 - 使用U-map的高度减去转换后的坐标
        int converted_y = yoloBbox.y / row_downsample;
        int u_height = yoloBbox.height / row_downsample;
        
        // 检查是否需要翻转Y坐标
        int u_y = converted_y;
        if (u_map_height > 0) {
            // 翻转Y坐标系，考虑U-map的高度
            u_y = u_map_height - converted_y - u_height;
        }
        
        int u_width = yoloBbox.width * col_scale;
        
        return cv::Rect(u_x, u_y, u_width, u_height);
    }
    
    void dynamicDetector::publishUVImages(){
        // 检查 uvDetector_ 是否已初始化
        if (this->uvDetector_ == NULL) {
            return;
        }
        
        // 复制图像，避免与uvDetector内部绘制的结果重叠
        cv::Mat depth_show_copy;
        cv::Mat U_map_show_copy;
        cv::Mat bird_view_copy;
        
        if (this->uvDetector_->depth_show.data) {
            depth_show_copy = this->uvDetector_->depth_show.clone();
        }
        if (this->uvDetector_->U_map_show.data) {
            U_map_show_copy = this->uvDetector_->U_map_show.clone();
        }
        if (this->uvDetector_->bird_view.data) {
            bird_view_copy = this->uvDetector_->bird_view.clone();
        }
        
        // 仅当检测到目标时才绘制YOLO检测框
        if (this->targetDetected_ && this->yoloDetectionResults_.detections.size() != 0 && !depth_show_copy.empty() && !U_map_show_copy.empty())
        {
            for (size_t i = 0; i < this->yoloDetectionResults_.detections.size(); i++) {
                // 从Detection2D获取边界框信息
                vision_msgs::Detection2D detection = this->yoloDetectionResults_.detections[i];
                // 从Detection2D创建cv::Rect
                cv::Rect yoloRect;
                // 从Detection2D中提取信息创建边界框
                // bbox_center是检测框中心点坐标，size_x和size_y是框的宽度和高度
                float center_x = detection.bbox.center.x;
                float center_y = detection.bbox.center.y;
                float width = detection.bbox.size_x;
                float height = detection.bbox.size_y;
                yoloRect = cv::Rect(center_x - width/2, center_y - height/2, width, height);
                
                // 使用红色(0,0,255)绘制YOLO检测框
                rectangle(depth_show_copy, yoloRect, cv::Scalar(0, 0, 255), 3);

                // 转换YOLO检测框到U-map坐标系
                cv::Rect uMapRect = convertBboxToUMap(yoloRect);
                rectangle(U_map_show_copy, uMapRect, cv::Scalar(0, 0, 255), 3);
            }
        }

        // 发布图像
        sensor_msgs::ImagePtr depthMsg = cv_bridge::CvImage(std_msgs::Header(), "bgr8", depth_show_copy).toImageMsg();
        this->uvDepthMapPub_.publish(depthMsg);

        sensor_msgs::ImagePtr uMapMsg = cv_bridge::CvImage(std_msgs::Header(), "bgr8", U_map_show_copy).toImageMsg();
        this->uDepthMapPub_.publish(uMapMsg);
        
        sensor_msgs::ImagePtr birdBoxMsg = cv_bridge::CvImage(std_msgs::Header(), "bgr8", bird_view_copy).toImageMsg();  
        this->uvBirdViewPub_.publish(birdBoxMsg);     
    }

    void dynamicDetector::publishYoloImages(){
        // 只有当YOLO检测到目标并且深度图不为空时才处理
        if (this->targetDetected_ && !this->yoloDetectionResults_.detections.empty() && !this->alignedDepthImage_.empty()) {
            // 创建彩色深度图的副本用于绘制
            cv::Mat depthImageCopy;
            if (!this->detectedAlignedDepthImg_.empty()) {
                depthImageCopy = this->detectedAlignedDepthImg_.clone();
                
                // 在深度图上绘制YOLO检测框
                for (size_t i = 0; i < this->yoloDetectionResults_.detections.size(); i++) {
                    // 从Detection2D获取边界框信息
                    vision_msgs::Detection2D detection = this->yoloDetectionResults_.detections[i];
                    // 计算边界框的位置和大小
                    float center_x = detection.bbox.center.x;
                    float center_y = detection.bbox.center.y;
                    float width = detection.bbox.size_x;
                    float height = detection.bbox.size_y;
                    
                    // 创建OpenCV矩形
                    cv::Rect yoloRect(center_x - width/2, center_y - height/2, width, height);
                    
                    // 使用红色(0,0,255)绘制YOLO检测框，线宽为2
                    cv::rectangle(depthImageCopy, yoloRect, cv::Scalar(0, 0, 255), 2);
                    
                    // 可选：添加标签
                    std::string label = "Object";
                    cv::putText(depthImageCopy, label, cv::Point(yoloRect.x, yoloRect.y - 5),
                                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
                }
                
                // 更新检测后的深度图
                this->detectedAlignedDepthImg_ = depthImageCopy;
            }
        }
        
        // 发布检测后的深度图
        if (!this->detectedAlignedDepthImg_.empty()) {
            sensor_msgs::ImagePtr detectedDepthImgMsg = cv_bridge::CvImage(std_msgs::Header(), "bgr8", this->detectedAlignedDepthImg_).toImageMsg();
            this->detectedAlignedDepthImgPub_.publish(detectedDepthImgMsg);
        }
    }

    void dynamicDetector::publishColorImages(){
        if (!this->detectedColorImage_.empty()) {
            sensor_msgs::ImagePtr detectedColorImgMsg = cv_bridge::CvImage(std_msgs::Header(), "bgr8", this->detectedColorImage_).toImageMsg();
            this->detectedColorImgPub_.publish(detectedColorImgMsg);
        }
    }

    void dynamicDetector::publishPoints(const std::vector<Eigen::Vector3d>& points, const ros::Publisher& publisher){
        pcl::PointXYZ pt;
        pcl::PointCloud<pcl::PointXYZ> cloud;        
        for (size_t i=0; i<points.size(); ++i){
            pt.x = points[i](0);
            pt.y = points[i](1);
            pt.z = points[i](2);
            cloud.push_back(pt);
        }    
        cloud.width = cloud.points.size();
        cloud.height = 1;
        cloud.is_dense = true;
        cloud.header.frame_id = "world";

        sensor_msgs::PointCloud2 cloudMsg;
        pcl::toROSMsg(cloud, cloudMsg);
        publisher.publish(cloudMsg);
    }


    void dynamicDetector::publish3dBox(const std::vector<box3D>& boxes, const ros::Publisher& publisher, double r, double g, double b) {
        // visualization using bounding boxes 
        visualization_msgs::Marker line;
        visualization_msgs::MarkerArray lines;
        line.header.frame_id = "world";
        line.type = visualization_msgs::Marker::LINE_LIST;
        line.action = visualization_msgs::Marker::ADD;
        line.ns = "box3D";  
        line.scale.x = 0.06;
        line.color.r = r;
        line.color.g = g;
        line.color.b = b;
        line.color.a = 1.0;
        line.lifetime = ros::Duration(0.1);
        
        for(size_t i = 0; i < boxes.size(); i++){
            // Skip invalid boxes
            if (std::isnan(boxes[i].x) || std::isnan(boxes[i].y) || std::isnan(boxes[i].z) ||
                std::isnan(boxes[i].x_width) || std::isnan(boxes[i].y_width) || std::isnan(boxes[i].z_width) ||
                boxes[i].x_width <= 0 || boxes[i].y_width <= 0 || boxes[i].z_width <= 0) {
                continue;
            }

            // for estimated bbox, using a different color
            if (boxes[i].is_estimated){
                 line.color.r = 0.8;
                 line.color.g = 0.2;
                 line.color.b = 0.0;
                 line.color.a = 1.0;
            }

            // visualization msgs
            line.text = " Vx " + std::to_string(boxes[i].Vx) + " Vy " + std::to_string(boxes[i].Vy);
            double x = boxes[i].x; 
            double y = boxes[i].y; 
            double z = boxes[i].z; 

            // 使用物体的实际尺寸，确保尺寸为正数且不为0
            double x_width = std::max(0.01, boxes[i].x_width);
            double y_width = std::max(0.01, boxes[i].y_width);
            double z_width = std::max(0.01, boxes[i].z_width);
            
            vector<geometry_msgs::Point> verts;
            geometry_msgs::Point p;
            
            // 确保各个顶点的坐标关系满足min<=max（避免渲染错误）
            double x_min = x - x_width/2.0;
            double y_min = y - y_width/2.0;
            double z_min = z - z_width/2.0;
            double x_max = x + x_width/2.0;
            double y_max = y + y_width/2.0;
            double z_max = z + z_width/2.0;
            
            // 确保最小值小于最大值
            if (x_min > x_max) std::swap(x_min, x_max);
            if (y_min > y_max) std::swap(y_min, y_max);
            if (z_min > z_max) std::swap(z_min, z_max);
            
            // 再次验证min <= max
            if (x_min > x_max || y_min > y_max || z_min > z_max) {
                continue;  // 跳过此无效边界框
            }
            
            // vertice 0
            p.x = x_min; p.y = y_min; p.z = z_min;
            verts.push_back(p);

            // vertice 1
            p.x = x_min; p.y = y_max; p.z = z_min;
            verts.push_back(p);

            // vertice 2
            p.x = x_max; p.y = y_max; p.z = z_min;
            verts.push_back(p);

            // vertice 3
            p.x = x_max; p.y = y_min; p.z = z_min;
            verts.push_back(p);

            // vertice 4
            p.x = x_min; p.y = y_min; p.z = z_max;
            verts.push_back(p);

            // vertice 5
            p.x = x_min; p.y = y_max; p.z = z_max;
            verts.push_back(p);

            // vertice 6
            p.x = x_max; p.y = y_max; p.z = z_max;
            verts.push_back(p);

            // vertice 7
            p.x = x_max; p.y = y_min; p.z = z_max;
            verts.push_back(p);
            
            int vert_idx[12][2] = {
                {0,1},
                {1,2},
                {2,3},
                {0,3},
                {0,4},
                {1,5},
                {3,7},
                {2,6},
                {4,5},
                {5,6},
                {4,7},
                {6,7}
            };
            
            for (size_t i=0;i<12;i++){
                line.points.push_back(verts[vert_idx[i][0]]);
                line.points.push_back(verts[vert_idx[i][1]]);
            }
            
            lines.markers.push_back(line);
            
            line.id++;
        }
        // publish
        publisher.publish(lines);
    }

    void dynamicDetector::publishHistoryTraj(){
        visualization_msgs::MarkerArray trajMsg;
        int countMarker = 0;
        for (size_t i=0; i<this->boxHist_.size(); ++i){
            visualization_msgs::Marker traj;
            traj.header.frame_id = "world";
            traj.header.stamp = ros::Time::now();
            traj.ns = "dynamic_detector";
            traj.id = countMarker;
            traj.type = visualization_msgs::Marker::LINE_LIST;
            traj.scale.x = 0.03;
            traj.scale.y = 0.03;
            traj.scale.z = 0.03;
            traj.color.a = 1.0; // Don't forget to set the alpha!
            traj.color.r = 0.0;
            traj.color.g = 1.0;
            traj.color.b = 0.0;
            for (size_t j=0; j<this->boxHist_[i].size()-1; ++j){
                geometry_msgs::Point p1, p2;
                onboardDetector::box3D box1 = this->boxHist_[i][j];
                onboardDetector::box3D box2 = this->boxHist_[i][j+1];
                p1.x = box1.x; p1.y = box1.y; p1.z = box1.z;
                p2.x = box2.x; p2.y = box2.y; p2.z = box2.z;
                traj.points.push_back(p1);
                traj.points.push_back(p2);
            }

            ++countMarker;
            trajMsg.markers.push_back(traj);
        }
        this->historyTrajPub_.publish(trajMsg);
    }

    void dynamicDetector::publishVelVis(){ // publish velocities for all tracked objects
        visualization_msgs::MarkerArray velVisMsg;
        int countMarker = 0;
        for (size_t i=0; i<this->trackedBBoxes_.size(); ++i){
            visualization_msgs::Marker velMarker;
            velMarker.header.frame_id = "world";
            velMarker.header.stamp = ros::Time::now();
            velMarker.ns = "dynamic_detector";
            velMarker.id =  countMarker;
            velMarker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
            velMarker.pose.position.x = this->trackedBBoxes_[i].x;
            velMarker.pose.position.y = this->trackedBBoxes_[i].y;
            velMarker.pose.position.z = this->trackedBBoxes_[i].z + this->trackedBBoxes_[i].z_width/2. + 0.3;
            velMarker.scale.x = 0.15;
            velMarker.scale.y = 0.15;
            velMarker.scale.z = 0.15;
            velMarker.color.a = 1.0;
            velMarker.color.r = 1.0;
            velMarker.color.g = 0.0;
            velMarker.color.b = 0.0;
            velMarker.lifetime = ros::Duration(0.1);
            double vx = this->trackedBBoxes_[i].Vx;
            double vy = this->trackedBBoxes_[i].Vy;
            double vNorm = sqrt(vx*vx+vy*vy);
            std::string velText = "Vx=" + std::to_string(vx) + ", Vy=" + std::to_string(vy) + ", |V|=" + std::to_string(vNorm);
            velMarker.text = velText;
            velVisMsg.markers.push_back(velMarker);
            ++countMarker;
        }
        this->velVisPub_.publish(velVisMsg);
    }


    void dynamicDetector::transformBBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size, const Eigen::Vector3d& position, const Eigen::Matrix3d& orientation,
                                               Eigen::Vector3d& newCenter, Eigen::Vector3d& newSize){
        double x = center(0); 
        double y = center(1);
        double z = center(2);
        double xWidth = size(0);
        double yWidth = size(1);
        double zWidth = size(2);

        // get 8 bouding boxes coordinates in the camera frame
        Eigen::Vector3d p1 (x+xWidth/2.0, y+yWidth/2.0, z+zWidth/2.0);
        Eigen::Vector3d p2 (x+xWidth/2.0, y+yWidth/2.0, z-zWidth/2.0);
        Eigen::Vector3d p3 (x+xWidth/2.0, y-yWidth/2.0, z+zWidth/2.0);
        Eigen::Vector3d p4 (x+xWidth/2.0, y-yWidth/2.0, z-zWidth/2.0);
        Eigen::Vector3d p5 (x-xWidth/2.0, y+yWidth/2.0, z+zWidth/2.0);
        Eigen::Vector3d p6 (x-xWidth/2.0, y+yWidth/2.0, z-zWidth/2.0);
        Eigen::Vector3d p7 (x-xWidth/2.0, y-yWidth/2.0, z+zWidth/2.0);
        Eigen::Vector3d p8 (x-xWidth/2.0, y-yWidth/2.0, z-zWidth/2.0);

        // transform 8 points to the map coordinate frame
        Eigen::Vector3d p1m = orientation * p1 + position;
        Eigen::Vector3d p2m = orientation * p2 + position;
        Eigen::Vector3d p3m = orientation * p3 + position;
        Eigen::Vector3d p4m = orientation * p4 + position;
        Eigen::Vector3d p5m = orientation * p5 + position;
        Eigen::Vector3d p6m = orientation * p6 + position;
        Eigen::Vector3d p7m = orientation * p7 + position;
        Eigen::Vector3d p8m = orientation * p8 + position;
        std::vector<Eigen::Vector3d> pointsMap {p1m, p2m, p3m, p4m, p5m, p6m, p7m, p8m};

        // find max min in x, y, z directions
        double xmin=p1m(0); double xmax=p1m(0); 
        double ymin=p1m(1); double ymax=p1m(1);
        double zmin=p1m(2); double zmax=p1m(2);
        for (Eigen::Vector3d pm : pointsMap){
            if (pm(0) < xmin){xmin = pm(0);}
            if (pm(0) > xmax){xmax = pm(0);}
            if (pm(1) < ymin){ymin = pm(1);}
            if (pm(1) > ymax){ymax = pm(1);}
            if (pm(2) < zmin){zmin = pm(2);}
            if (pm(2) > zmax){zmax = pm(2);}
        }
        newCenter(0) = (xmin + xmax)/2.0;
        newCenter(1) = (ymin + ymax)/2.0;
        newCenter(2) = (zmin + zmax)/2.0;
        newSize(0) = xmax - xmin;
        newSize(1) = ymax - ymin;
        newSize(2) = zmax - zmin;
    }

    bool dynamicDetector::isInFov(const Eigen::Vector3d& position, const Eigen::Matrix3d& orientation, Eigen::Vector3d& point){
        Eigen::Vector3d worldRay = point - position;
        Eigen::Vector3d camUnitX(1,0,0);
        Eigen::Vector3d camUnitY(0,1,0);
        Eigen::Vector3d camUnitZ(0,0,1);
        Eigen::Vector3d camRay;
        Eigen::Vector3d displacement; 
    
        // z is in depth direction in camera coord
        camRay = orientation.inverse()*worldRay;
        double camRayX = abs(camRay.dot(camUnitX));
        double camRayY = abs(camRay.dot(camUnitY));
        double camRayZ = abs(camRay.dot(camUnitZ));

        double htan = camRayX/camRayZ;
        double vtan = camRayY/camRayZ;
        
        double pi = 3.1415926;
        return htan<tan(42*pi/180) && vtan<tan(28*pi/180) && camRayZ<this->depthMaxValue_;
    }
    
    int dynamicDetector::getBestOverlapBBox(const onboardDetector::box3D& currBBox, const std::vector<onboardDetector::box3D>& targetBBoxes, double& bestIOU){
        bestIOU = 0.0;
        int bestIOUIdx = -1; // no match
        for (size_t i=0; i<targetBBoxes.size(); ++i){
            onboardDetector::box3D targetBBox = targetBBoxes[i];
            double IOU = this->calBoxIOU(currBBox, targetBBox);
            if (IOU > bestIOU){
                bestIOU = IOU;
                bestIOUIdx = i;
            }
        }
        return bestIOUIdx;
    }

    // user functions
    void dynamicDetector::getDynamicObstacles(std::vector<onboardDetector::box3D>& incomeDynamicBBoxes, const Eigen::Vector3d &robotSize){
        incomeDynamicBBoxes.clear();
        for (int i=0; i<int(this->dynamicBBoxes_.size()); i++){
            onboardDetector::box3D box = this->dynamicBBoxes_[i];
            box.x_width += robotSize(0);
            box.y_width += robotSize(1);
            box.z_width += robotSize(2);
            incomeDynamicBBoxes.push_back(box);
        }
    }

    void dynamicDetector::getDynamicObstaclesHist(std::vector<std::vector<Eigen::Vector3d>>& posHist, std::vector<std::vector<Eigen::Vector3d>>& velHist, std::vector<std::vector<Eigen::Vector3d>>& accHist, std::vector<std::vector<Eigen::Vector3d>>& sizeHist, const Eigen::Vector3d &robotSize){
		posHist.clear();
        velHist.clear();
        sizeHist.clear();
        accHist.clear();

        if (this->boxHist_.size()){
            for (size_t i=0 ; i<this->boxHist_.size() ; ++i){
                if (this->boxHist_[i][0].is_dynamic or this->boxHist_[i][0].is_human){   
                    bool findMatch = false;     
                    if (this->constrainSize_){
                        for (Eigen::Vector3d targetSize : this->targetObjectSize_){
                            double xdiff = std::abs(this->boxHist_[i][0].x_width - targetSize(0));
                            double ydiff = std::abs(this->boxHist_[i][0].y_width - targetSize(1));
                            double zdiff = std::abs(this->boxHist_[i][0].z_width - targetSize(2)); 
                            if (xdiff < 0.8 and ydiff < 0.8 and zdiff < 1.0){
                                findMatch = true;
                            }
                        }
                    }
                    else{
                        findMatch = true;
                    }
                    if (findMatch){
                        std::vector<Eigen::Vector3d> obPosHist, obVelHist, obSizeHist, obAccHist;
                        for (size_t j=0; j<this->boxHist_[i].size() ; ++j){
                            Eigen::Vector3d pos(this->boxHist_[i][j].x, this->boxHist_[i][j].y, this->boxHist_[i][j].z);
                            Eigen::Vector3d vel(this->boxHist_[i][j].Vx, this->boxHist_[i][j].Vy, 0);
                            Eigen::Vector3d size(this->boxHist_[i][j].x_width, this->boxHist_[i][j].y_width, this->boxHist_[i][j].z_width);
                            Eigen::Vector3d acc(this->boxHist_[i][j].Ax, this->boxHist_[i][j].Ay, 0);
                            size += robotSize;
                            obPosHist.push_back(pos);
                            obVelHist.push_back(vel);
                            obSizeHist.push_back(size);
                            obAccHist.push_back(acc);
                        }
                        posHist.push_back(obPosHist);
                        velHist.push_back(obVelHist);
                        sizeHist.push_back(obSizeHist);
                        accHist.push_back(obAccHist);
                    }
                }
            }
        }
	}

    void dynamicDetector::updatePoseHist(){
        if (int(this->positionHist_.size()) == this->skipFrame_){
            this->positionHist_.pop_back();
        }
        else{
            this->positionHist_.push_front(this->position_);
        }
        if (int(this->orientationHist_.size()) == this->skipFrame_){
            this->orientationHist_.pop_back();
        }
        else{
            this->orientationHist_.push_front(this->orientation_);
        }
    }

    // 添加球体位置回调函数实现
    void dynamicDetector::ballPoseCB(const geometry_msgs::PoseStampedConstPtr& pose){
        // 更新球体位置信息
        this->ballPose_ = *pose;
        this->ballPoseReceived_ = true;
    }

    bool dynamicDetector::isBallInView(const Eigen::Vector3d& position) {
        // 将世界坐标系中的点转换到相机坐标系
        Eigen::Vector3d positionCam = this->orientationColor_.inverse() * (position - this->positionColor_);
        
        // 检查点是否在相机前方
        if (positionCam(2) <= 0) {
            return false;
        }
        
        // 投影到图像平面
        int centerX = static_cast<int>((this->fxC_ * positionCam(0) / positionCam(2)) + this->cxC_);
        int centerY = static_cast<int>((this->fyC_ * positionCam(1) / positionCam(2)) + this->cyC_);
        
        // 检查投影点是否在图像范围内，考虑一些边距
        int margin = 10;
        return centerX >= margin && centerX < this->imgCols_ - margin && 
               centerY >= margin && centerY < this->imgRows_ - margin;
    }

    // 添加检测状态回调函数
    void dynamicDetector::detectionStatusCB(const std_msgs::BoolConstPtr& status) {
        this->targetDetected_ = status->data;
        // ROS_DEBUG("检测状态更新: %s", this->targetDetected_ ? "已检测到目标" : "未检测到目标");
    }

    // ========================== 恒速KF对比实验函数 ==========================

    void dynamicDetector::kalmanFilterAndUpdateHistVel(const std::vector<int>& bestMatch, const std::vector<int> &boxOOR){
        // 恒速KF对比实验：使用恒速模型进行卡尔曼滤波跟踪
        
        std::vector<std::deque<onboardDetector::box3D>> boxHistVelTemp; 
        std::vector<onboardDetector::kalman_filter> filtersVelTemp;
        std::deque<onboardDetector::box3D> newSingleBoxHist;
        onboardDetector::kalman_filter newFilter;
        std::vector<onboardDetector::box3D> trackedBBoxesVelTemp;

        newSingleBoxHist.resize(0);
        int numObjs = this->filteredBBoxes_.size();

        // 初始化恒速KF历史（如果尚未初始化）
        if (this->boxHistVel_.size() == 0 && numObjs > 0) {
            this->boxHistVel_.resize(numObjs);
            for (int i = 0; i < numObjs; ++i) {
                this->boxHistVel_[i].push_back(this->filteredBBoxes_[i]);
                MatrixXd states, A, B, H, P, Q, R;
                this->kalmanFilterMatrixVel(this->filteredBBoxes_[i], states, A, B, H, P, Q, R);
                onboardDetector::kalman_filter initFilter;
                initFilter.setup(states, A, B, H, P, Q, R);
                this->filtersVel_.push_back(initFilter);
            }
        }

        for (int i = 0; i < numObjs; i++){
            onboardDetector::box3D newEstimatedBBox;

            if (bestMatch[i] >= 0 && bestMatch[i] < int(this->boxHistVel_.size())){
                boxHistVelTemp.push_back(this->boxHistVel_[bestMatch[i]]);
                filtersVelTemp.push_back(this->filtersVel_[bestMatch[i]]);

                // 使用恒速卡尔曼滤波器进行状态估计
                onboardDetector::box3D currDetectedBBox = this->filteredBBoxes_[i];

                // 内联计算观测值 (使用 boxHistVel_ 而不是 boxHist_)
                Eigen::MatrixXd Z;
                Z.resize(4, 1);
                Z(0) = currDetectedBBox.x;
                Z(1) = currDetectedBBox.y;
                
                // 使用 boxHistVelTemp 中刚刚添加的历史来计算速度
                int k = this->kfAvgFrames_;
                int historySize = boxHistVelTemp.back().size();
                if (historySize < k) {
                    k = historySize;
                }
                if (k > 0) {
                    onboardDetector::box3D prevMatchBBox = boxHistVelTemp.back()[k-1];
                    Z(2) = (currDetectedBBox.x - prevMatchBBox.x) / (this->dt_ * k);
                    Z(3) = (currDetectedBBox.y - prevMatchBBox.y) / (this->dt_ * k);
                } else {
                    Z(2) = 0.0;
                    Z(3) = 0.0;
                }
                
                filtersVelTemp.back().estimate(Z, MatrixXd::Zero(4,1));
                
                newEstimatedBBox.x = filtersVelTemp.back().output(0);
                newEstimatedBBox.y = filtersVelTemp.back().output(1);
                newEstimatedBBox.z = currDetectedBBox.z;
                newEstimatedBBox.Vx = filtersVelTemp.back().output(2);
                newEstimatedBBox.Vy = filtersVelTemp.back().output(3);
                newEstimatedBBox.Ax = 0;  // 恒速模型不估计加速度
                newEstimatedBBox.Ay = 0;
                newEstimatedBBox.x_width = currDetectedBBox.x_width;
                newEstimatedBBox.y_width = currDetectedBBox.y_width;
                newEstimatedBBox.z_width = currDetectedBBox.z_width;
                newEstimatedBBox.is_dynamic = currDetectedBBox.is_dynamic;
                newEstimatedBBox.is_human = currDetectedBBox.is_human;
                newEstimatedBBox.is_estimated = false;
            }
            else{
                boxHistVelTemp.push_back(newSingleBoxHist);

                // 创建新的恒速卡尔曼滤波器
                onboardDetector::box3D currDetectedBBox = this->filteredBBoxes_[i];
                MatrixXd states, A, B, H, P, Q, R;    
                this->kalmanFilterMatrixVel(currDetectedBBox, states, A, B, H, P, Q, R);
                
                newFilter.setup(states, A, B, H, P, Q, R);
                filtersVelTemp.push_back(newFilter);
                newEstimatedBBox = currDetectedBBox;
                newEstimatedBBox.Ax = 0;
                newEstimatedBBox.Ay = 0;
            }

            // 历史管理
            if (int(boxHistVelTemp[i].size()) == this->histSize_){
                boxHistVelTemp[i].pop_back();
            }
            boxHistVelTemp[i].push_front(newEstimatedBBox); 
            trackedBBoxesVelTemp.push_back(newEstimatedBBox);
        }

        // 处理超出范围的障碍物预测
        if (boxOOR.size()){
            for (int i = 0; i < int(boxOOR.size()); i++){
                if (boxOOR[i] && i < int(this->boxHistVel_.size()) && 
                    this->getEstimateFrameNum(this->boxHistVel_[i]) < std::min(this->predSize_, this->histSize_-1)){
                    
                    onboardDetector::box3D currDetectedBBox = this->boxHistVel_[i][0];
                    currDetectedBBox.x += this->dt_ * currDetectedBBox.Vx;
                    currDetectedBBox.y += this->dt_ * currDetectedBBox.Vy;

                    boxHistVelTemp.push_back(this->boxHistVel_[i]);
                    filtersVelTemp.push_back(this->filtersVel_[i]);

                    // 内联计算观测值 (使用 boxHistVelTemp 而不是 boxHist_)
                    Eigen::MatrixXd Z;
                    Z.resize(4, 1);
                    Z(0) = currDetectedBBox.x;
                    Z(1) = currDetectedBBox.y;
                    
                    int k = this->kfAvgFrames_;
                    int historySize = boxHistVelTemp.back().size();
                    if (historySize < k) {
                        k = historySize;
                    }
                    if (k > 0) {
                        onboardDetector::box3D prevMatchBBox = boxHistVelTemp.back()[k-1];
                        Z(2) = (currDetectedBBox.x - prevMatchBBox.x) / (this->dt_ * k);
                        Z(3) = (currDetectedBBox.y - prevMatchBBox.y) / (this->dt_ * k);
                    } else {
                        Z(2) = 0.0;
                        Z(3) = 0.0;
                    }
                    
                    filtersVelTemp.back().estimate(Z, MatrixXd::Zero(4, 1));
                    
                    onboardDetector::box3D newEstimatedBBox;
                    newEstimatedBBox.x = filtersVelTemp.back().output(0);
                    newEstimatedBBox.y = filtersVelTemp.back().output(1);
                    newEstimatedBBox.z = currDetectedBBox.z;
                    newEstimatedBBox.Vx = filtersVelTemp.back().output(2);
                    newEstimatedBBox.Vy = filtersVelTemp.back().output(3);
                    newEstimatedBBox.Ax = 0;
                    newEstimatedBBox.Ay = 0;
                    newEstimatedBBox.x_width = currDetectedBBox.x_width;
                    newEstimatedBBox.y_width = currDetectedBBox.y_width;
                    newEstimatedBBox.z_width = currDetectedBBox.z_width;
                    newEstimatedBBox.is_dynamic = true;
                    newEstimatedBBox.is_human = currDetectedBBox.is_human;
                    newEstimatedBBox.is_estimated = true;
                    newEstimatedBBox.is_dynamic_candidate = true;

                    if (int(boxHistVelTemp.back().size()) == this->histSize_){
                        boxHistVelTemp.back().pop_back();
                    }
                    boxHistVelTemp.back().push_front(newEstimatedBBox);
                    trackedBBoxesVelTemp.push_back(newEstimatedBBox);
                }
            }
        }

        // 更新恒速KF历史
        this->boxHistVel_ = boxHistVelTemp;
        this->filtersVel_ = filtersVelTemp;
        this->trackedBBoxesVel_ = trackedBBoxesVelTemp;
    }

    void dynamicDetector::classifyDynamicObstaclesVel(){
        // 恒速KF对比实验：分类恒速KF跟踪到的动态障碍物
        // 使用与原始分类相同的逻辑，但基于恒速KF的跟踪结果
        
        std::vector<onboardDetector::box3D> dynamicBBoxesVelTemp;

        for (size_t i = 0; i < this->boxHistVel_.size(); ++i){
            // CASE 0: 预测的动态障碍物
            if (this->boxHistVel_[i].size() > 0 && this->boxHistVel_[i][0].is_estimated){
                onboardDetector::box3D estimatedBBox;
                this->getEstimateBox(this->boxHistVel_[i], estimatedBBox);
                if (this->constrainSize_){
                    bool findMatch = false;
                    for (Eigen::Vector3d targetSize : this->targetObjectSize_){
                        double xdiff = std::abs(this->boxHistVel_[i][0].x_width - targetSize(0));
                        double ydiff = std::abs(this->boxHistVel_[i][0].y_width - targetSize(1));
                        double zdiff = std::abs(this->boxHistVel_[i][0].z_width - targetSize(2)); 
                        if (xdiff < 0.8 && ydiff < 0.8 && zdiff < 1.0){
                            findMatch = true;
                        }
                    }
                    if (findMatch){
                        dynamicBBoxesVelTemp.push_back(estimatedBBox);
                    }
                }
                else{
                    dynamicBBoxesVelTemp.push_back(estimatedBBox);
                }
                continue; 
            }

            // CASE I: YOLO识别为动态障碍物
            if (this->boxHistVel_.size() > i && this->boxHistVel_[i].size() > 0 && 
                this->boxHistVel_[i][0].is_human){
                dynamicBBoxesVelTemp.push_back(this->boxHistVel_[i][0]);
                continue;
            }

            // CASE III: 强制动态（如果障碍物在连续多帧中被分类为动态）
            int dynaFrames = 0;
            if (int(this->boxHistVel_[i].size()) > this->forceDynaCheckRange_){
                for (int j = 1; j < this->forceDynaCheckRange_ + 1; ++j){
                    if (this->boxHistVel_[i][j].is_dynamic){
                        ++dynaFrames;
                    }
                }
            }

            if (dynaFrames >= this->forceDynaFrames_){
                this->boxHistVel_[i][0].is_dynamic = true;
                dynamicBBoxesVelTemp.push_back(this->boxHistVel_[i][0]);
                continue;
            }

            // 基于速度阈值的简化分类
            if (this->boxHistVel_[i].size() > 0){
                Eigen::Vector3d Vkf(0., 0., 0.);
                Vkf(0) = this->boxHistVel_[i][0].Vx;
                Vkf(1) = this->boxHistVel_[i][0].Vy;
                double velNorm = Vkf.norm();

                if (velNorm >= this->dynaVelThresh_){
                    this->boxHistVel_[i][0].is_dynamic_candidate = true;
                    
                    int dynaConsistCount = 0;
                    if (int(this->boxHistVel_[i].size()) >= this->dynamicConsistThresh_){
                        for (int j = 0; j < this->dynamicConsistThresh_; ++j){
                            if (this->boxHistVel_[i][j].is_dynamic_candidate){
                                ++dynaConsistCount;
                            }
                        }
                    }            
                    if (dynaConsistCount == this->dynamicConsistThresh_){
                        this->boxHistVel_[i][0].is_dynamic = true;
                        dynamicBBoxesVelTemp.push_back(this->boxHistVel_[i][0]);    
                    }
                }
            }
        }

        // 尺寸约束过滤
        if (this->constrainSize_){
            std::vector<onboardDetector::box3D> dynamicBBoxesBeforeConstrain = dynamicBBoxesVelTemp;
            dynamicBBoxesVelTemp.clear();

            for (onboardDetector::box3D ob : dynamicBBoxesBeforeConstrain){
                if (!ob.is_estimated){
                    bool findMatch = false;
                    for (Eigen::Vector3d targetSize : this->targetObjectSize_){
                        double xdiff = std::abs(ob.x_width - targetSize(0));
                        double ydiff = std::abs(ob.y_width - targetSize(1));
                        double zdiff = std::abs(ob.z_width - targetSize(2)); 
                        if (xdiff < 0.8 && ydiff < 0.8 && zdiff < 1.0){
                            findMatch = true;
                        }
                    }
                    if (findMatch){
                        dynamicBBoxesVelTemp.push_back(ob);
                    }
                }
                else{
                    dynamicBBoxesVelTemp.push_back(ob);
                }
            }
        }

        this->dynamicBBoxesVel_ = dynamicBBoxesVelTemp;
    }

    void dynamicDetector::publishVelKfVisualization(){
        // 恒速KF对比实验：发布恒速KF结果的可视化
        // 使用橙色/黄色进行区分
        
        // 1. 发布恒速KF动态边界框 (橙色)
        this->publish3dBox(this->dynamicBBoxesVel_, this->dynamicBBoxesVelPub_, 1.0, 0.5, 0.0);

        // 2. 发布恒速KF动态障碍物位置 (黄色球体)
        visualization_msgs::MarkerArray markerArray;
        for (size_t i = 0; i < this->dynamicBBoxesVel_.size(); ++i) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = "world";
            marker.header.stamp = ros::Time::now();
            marker.ns = "dynamic_positions_vel";
            marker.id = i;
            marker.type = visualization_msgs::Marker::SPHERE;
            marker.action = visualization_msgs::Marker::ADD;
            
            marker.pose.position.x = this->dynamicBBoxesVel_[i].x;
            marker.pose.position.y = this->dynamicBBoxesVel_[i].y;
            marker.pose.position.z = this->dynamicBBoxesVel_[i].z;
            marker.pose.orientation.w = 1.0;
            
            marker.scale.x = 0.2;
            marker.scale.y = 0.2;
            marker.scale.z = 0.2;
            
            // 黄色
            marker.color.r = 1.0;
            marker.color.g = 1.0;
            marker.color.b = 0.0;
            marker.color.a = 0.8;
            
            marker.lifetime = ros::Duration(0.1);
            markerArray.markers.push_back(marker);
        }
        this->dynamicPositionVelPub_.publish(markerArray);

        // 3. 发布 ObjectsStates 消息 (/states_vel)
        obj_state_msgs::ObjectsStates statesMsg;
        statesMsg.header.stamp = ros::Time::now();
        statesMsg.header.frame_id = "world";

        // 4. 发布 states_markers_vel 可视化
        visualization_msgs::MarkerArray statesMarkerArray;

        for (size_t i = 0; i < this->dynamicBBoxesVel_.size(); ++i) {
            // 创建 State 消息
            obj_state_msgs::State state;
            state.header.stamp = ros::Time::now();
            state.header.frame_id = "world";

            state.size.x = this->dynamicBBoxesVel_[i].x_width;
            state.size.y = this->dynamicBBoxesVel_[i].y_width;
            state.size.z = this->dynamicBBoxesVel_[i].z_width;

            state.position.x = this->dynamicBBoxesVel_[i].x;
            state.position.y = this->dynamicBBoxesVel_[i].y;
            state.position.z = this->dynamicBBoxesVel_[i].z;

            state.velocity.x = this->dynamicBBoxesVel_[i].Vx;
            state.velocity.y = this->dynamicBBoxesVel_[i].Vy;
            state.velocity.z = this->dynamicBBoxesVel_[i].Vz;

            state.acceleration.x = 0.0;  // 恒速模型
            state.acceleration.y = 0.0;
            state.acceleration.z = 0.0;

            state.poscov.x = 0.0;
            state.poscov.y = 0.0;
            state.poscov.z = 0.0;

            statesMsg.states.push_back(state);

            // 球体 Marker (橙色)
            visualization_msgs::Marker sphereMarker;
            sphereMarker.header = statesMsg.header;
            sphereMarker.ns = "obstacles_vel";
            sphereMarker.id = i * 3;
            sphereMarker.type = visualization_msgs::Marker::SPHERE;
            sphereMarker.action = visualization_msgs::Marker::ADD;

            sphereMarker.pose.position.x = state.position.x;
            sphereMarker.pose.position.y = state.position.y;
            sphereMarker.pose.position.z = state.position.z;
            sphereMarker.pose.orientation.w = 1.0;

            sphereMarker.scale.x = 0.3;
            sphereMarker.scale.y = 0.3;
            sphereMarker.scale.z = 0.3;

            // 橙色球体
            sphereMarker.color.r = 1.0;
            sphereMarker.color.g = 0.5;
            sphereMarker.color.b = 0.0;
            sphereMarker.color.a = 0.7;

            sphereMarker.lifetime = ros::Duration(0.5);
            statesMarkerArray.markers.push_back(sphereMarker);

            // 箭头 Marker (黄色)
            double velMag = std::sqrt(state.velocity.x * state.velocity.x + 
                                     state.velocity.y * state.velocity.y + 
                                     state.velocity.z * state.velocity.z);
            
            if (velMag > 0.01) {
                visualization_msgs::Marker arrowMarker;
                arrowMarker.header = statesMsg.header;
                arrowMarker.ns = "velocities_vel";
                arrowMarker.id = i * 3 + 1;
                arrowMarker.type = visualization_msgs::Marker::ARROW;
                arrowMarker.action = visualization_msgs::Marker::ADD;

                geometry_msgs::Point startPoint;
                startPoint.x = state.position.x;
                startPoint.y = state.position.y;
                startPoint.z = state.position.z;
                arrowMarker.points.push_back(startPoint);

                geometry_msgs::Point endPoint;
                endPoint.x = state.position.x + state.velocity.x * 0.5;
                endPoint.y = state.position.y + state.velocity.y * 0.5;
                endPoint.z = state.position.z + state.velocity.z * 0.5;
                arrowMarker.points.push_back(endPoint);

                arrowMarker.scale.x = 0.1;
                arrowMarker.scale.y = 0.2;
                arrowMarker.scale.z = 0.2;

                // 黄色箭头
                arrowMarker.color.r = 1.0;
                arrowMarker.color.g = 1.0;
                arrowMarker.color.b = 0.0;
                arrowMarker.color.a = 0.8;

                arrowMarker.lifetime = ros::Duration(0.5);
                statesMarkerArray.markers.push_back(arrowMarker);

                // 文本 Marker
                visualization_msgs::Marker textMarker;
                textMarker.header = statesMsg.header;
                textMarker.ns = "velocities_text_vel";
                textMarker.id = i * 3 + 2;
                textMarker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
                textMarker.action = visualization_msgs::Marker::ADD;

                textMarker.pose.position.x = state.position.x;
                textMarker.pose.position.y = state.position.y;
                textMarker.pose.position.z = state.position.z + 0.8;  // 稍微高一点以区分
                textMarker.pose.orientation.w = 1.0;

                textMarker.scale.z = 0.2;

                char velText[50];
                snprintf(velText, sizeof(velText), "CV:%.2fm/s", velMag);
                textMarker.text = velText;

                // 黄色文本
                textMarker.color.r = 1.0;
                textMarker.color.g = 1.0;
                textMarker.color.b = 0.0;
                textMarker.color.a = 1.0;

                textMarker.lifetime = ros::Duration(0.5);
                statesMarkerArray.markers.push_back(textMarker);
            }
        }

        this->statesVelPub_.publish(statesMsg);
        this->statesMarkersVelPub_.publish(statesMarkerArray);
    }
}