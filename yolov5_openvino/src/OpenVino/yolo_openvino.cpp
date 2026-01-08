#include "Openvino/yolo_openvino.hpp"    
#include "rclcpp/rclcpp.hpp"


#include "Openvino/yolo_label.hpp"

std::vector<cv::Scalar> colors = { cv::Scalar(0, 0, 255) , cv::Scalar(0, 255, 0) , cv::Scalar(255, 0, 0) ,
                                cv::Scalar(255, 255, 0) , cv::Scalar(0, 255, 255) , cv::Scalar(255, 0, 255) 
                                };

/*
void yolo_openvino::letterbox(std::vector<float>& paddings, std::vector<int> new_shape)
{
    // Get current image shape [height, width]
    int img_h = image.rows; 
    int img_w = image.cols;

    // Compute scale ratio(new / old) and target resized shape
    float scale = std::min(new_shape[1] * 1.0 / img_h, new_shape[0] * 1.0 / img_w);
    int resize_h = int(round(img_h * scale));
    int resize_w = int(round(img_w * scale));
    paddings[0] = scale;

    // Compute padding
    int pad_h = new_shape[1] - resize_h;
    int pad_w = new_shape[0] - resize_w;

    // Resize and pad image while meeting stride-multiple constraints
    cv::resize(image, image, cv::Size(resize_w, resize_h));

    // divide padding into 2 sides
    float half_h = pad_h * 1.0 / 2;
    float half_w = pad_w * 1.0 / 2;
    paddings[1] = half_h;
    paddings[2] = half_w;

    // Compute padding boarder
    int top = int(round(half_h - 0.1));
    int bottom = int(round(half_h + 0.1));
    int left = int(round(half_w - 0.1));
    int right = int(round(half_w + 0.1));

    // Add border
    cv::copyMakeBorder(image, image, top, bottom, left, right, 0, cv::Scalar(114, 114, 114));
}
*/
// ros::Subscriber imageSub;
yolo_openvino::yolo_openvino(std:: string model_file,  int label_mode)
{

    if(label_mode == 4)
    {
        class_names = class_label4;
    }
    else if(label_mode == 7)
    {
        class_names = class_label7;
    }
    // -------- Step 0. Set the parameters --------
    conf_threshold = 0.7;
    nms_threshold = 0.6;

    paddings = std::vector<float>(3);
    paddings[0] = 0.5;
    paddings[1] = 140;
    paddings[2] = 0;

    // ros::NodeHandle nh;
    // imageSub = nh.subscribe<sensor_msgs::Image>("/yolov5_openvino/image", 1, &yolo_openvino::getimage_Callback, this);

     // -------- Get OpenVINO runtime version --------
    // imageSub = nh.subscribe("/yolov5_openvino/image", 1, &yolo_openvino::getimage_Callback, this);

     // -------- Get OpenVINO runtime version --------
    std::cout << ov::get_openvino_version().description << ':' << ov::get_openvino_version().buildNumber << std::endl;

    // -------- Step 1. Initialize OpenVINO Runtime Core --------
    ov::Core core;

    // -------- Step 2. Compile the Model --------
    // auto compiled_model = core.compile_model(model_file, "GPU.1"); //GPU.1 is dGPU A770
    compiled_model = core.compile_model(model_file, "CPU"); //CPU
    input_port = compiled_model.input();

    // -------- Step 3. Create an Inference Request --------
    infer_request = compiled_model.create_infer_request();
}



std::vector<Object> yolo_openvino::detect(cv::Mat org_image_tmp, cv::Mat resized_image_tmp)
{
    org_image = org_image_tmp;
    resized_image = resized_image_tmp;
    std::vector<Object> detected_objects;
    yolo_num ++;
    
    auto start = std::chrono::high_resolution_clock::now(); //***Start Time***
    // -------- Step 4. Read a picture file and do the preprocess --------
    cv::Mat blob = cv::dnn::blobFromImage(resized_image, 1 / 255.0, cv::Size(640, 640), cv::Scalar(0, 0, 0), true);

    // -------- Step 5. Feed the blob into the input node of YOLOv5 -------
    // Get input port for model with one input

    ov::Tensor input_tensor(input_port.get_element_type(), input_port.get_shape(), blob.ptr(0));
    infer_request.set_input_tensor(input_tensor);

    // -------- Step 6. Start inference --------
    // auto start_infer = std::chrono::high_resolution_clock::now();
    infer_request.infer();
    // auto end_infer = std::chrono::high_resolution_clock::now();
    // std::chrono::duration<double> diff_infer = end_infer-start_infer;
    // std::cout << "Inference Time taken: " << std::chrono::duration_cast<std::chrono::milliseconds>(diff_infer).count() << " ms\n";

    // -------- Step 7. Get the inference result --------
    auto output = infer_request.get_output_tensor(0);
    auto output_shape = output.get_shape();
    // std::cout << "The shape of output tensor:"<<output_shape << std::endl;
    // 25200 x 85 Matrix 
    cv::Mat output_buffer(output_shape[1], output_shape[2], CV_32F, output.data());
    // std::cout << "Output Buffer Dimensions: " << output_buffer.rows << " x " << output_buffer.cols << std::endl;

    // -------- Step 8. Post-process the inference result -----------
    std::vector<cv::Rect> boxes;
    std::vector<int> class_ids;
    std::vector<float> class_scores; // 类别的置信度
    std::vector<float> confidences; // 检测目标的置信度
    // cx,cy,w,h,confidence,c1,c2,...c80
    for (int i = 0; i < output_buffer.rows; i++) {
        float confidence = output_buffer.at<float>(i, 4);
        if (confidence < conf_threshold) {
            continue;
        }
        // cv::Mat classes_scores = output_buffer.row(i).colRange(5, 85);
        cv::Mat classes_scores = output_buffer.row(i).colRange(5, class_names.size() + 5);
        cv::Point class_id;
        double score;
        cv::minMaxLoc(classes_scores, NULL, &score, NULL, &class_id);

        // std::cout << "置信度：" << score << std::endl;
        // class score: 0~1
        if (score > 0.5)
        {
            float cx = output_buffer.at<float>(i, 0);
            float cy = output_buffer.at<float>(i, 1);
            float w = output_buffer.at<float>(i, 2);
            float h = output_buffer.at<float>(i, 3);
            int left = static_cast<int>((cx - 0.5 * w - paddings[2]) / paddings[0]);
            int top = static_cast<int>((cy - 0.5 * h - paddings[1]) / paddings[0]);
            int width = static_cast<int>(w / paddings[0]);
            int height = static_cast<int>(h / paddings[0]);
            cv::Rect box;
            box.x = left;
            box.y = top;
            box.width = width;
            box.height = height;

            boxes.push_back(box);
            class_ids.push_back(class_id.x);
            class_scores.push_back(score);
            confidences.push_back(confidence);
        }
    }

    // NMS
    std::vector<int> indices;
    // cv::dnn::NMSBoxes(boxes, confidences, conf_threshold, nms_threshold, indices);
    cv::dnn::NMSBoxes(boxes, confidences, 0.5, 0.5, indices);
    // cv::dnn::NMSBoxesBatched(boxes, class_scores, class_ids, 0.7, 0.8, indices);


    // -------- Step 9. Visualize the detection results -----------
    for (size_t i = 0; i < indices.size(); i++) {
        int index = indices[i];
        int class_id = class_ids[index];

        // 将检测到的物体信息存储到detected_objects中，并最终返回
        Object obj;
        obj.label = class_id;
        obj.probability = class_scores[index];
        obj.rect = boxes[index];
        detected_objects.push_back(obj);

        cv::rectangle(org_image, boxes[index], colors[class_id % 6], 2, 8);
        std::string label = class_names[class_id] + ":" + std::to_string(class_scores[index]);
        cv::putText(org_image, label, cv::Point(boxes[index].tl().x, boxes[index].tl().y - 10), cv::FONT_HERSHEY_SIMPLEX, .5, colors[class_id % 6]);
    }

    // cv::imshow("yolov5检测结果", org_image);
    // cv::waitKey(1);
    // std::cout<<"检测到的物体数量："<<detected_objects.size()<<std::endl;
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> diff = end-start;
    return detected_objects;
    // std::cout << "All Time taken: " << diff.count() << " s\n";
}

std::vector<detect_result> yolo_openvino::detect()
{
    std::vector<detect_result> detected_objects;

    yolo_num ++;
    
    auto start = std::chrono::high_resolution_clock::now(); //***Start Time***
    // -------- Step 4. Read a picture file and do the preprocess --------
    cv::Mat blob = cv::dnn::blobFromImage(resized_image, 1 / 255.0, cv::Size(640, 640), cv::Scalar(0, 0, 0), true);

    // -------- Step 5. Feed the blob into the input node of YOLOv5 -------
    // Get input port for model with one input

    ov::Tensor input_tensor(input_port.get_element_type(), input_port.get_shape(), blob.ptr(0));
    infer_request.set_input_tensor(input_tensor);

    // -------- Step 6. Start inference --------
    infer_request.infer();

    // -------- Step 7. Get the inference result --------
    auto output = infer_request.get_output_tensor(0);
    auto output_shape = output.get_shape();
    // std::cout << "The shape of output tensor:"<<output_shape << std::endl;
    // 25200 x 85 Matrix 
    cv::Mat output_buffer(output_shape[1], output_shape[2], CV_32F, output.data());
    // std::cout << "Output Buffer Dimensions: " << output_buffer.rows << " x " << output_buffer.cols << std::endl;

    // -------- Step 8. Post-process the inference result -----------
    std::vector<cv::Rect> boxes;
    std::vector<int> class_ids;
    std::vector<float> class_scores; // 类别的置信度
    std::vector<float> confidences; // 检测目标的置信度
    // cx,cy,w,h,confidence,c1,c2,c3,c4
    for (int i = 0; i < output_buffer.rows; i++) { // output_buffer的每一行是一个边界框
        float confidence = output_buffer.at<float>(i, 4);
        if (confidence < conf_threshold) { // 这个地方有检测物体的概率，不论物体的种类
            continue;
        }
        // 每个种类的置信度 5~8列的置信度
        cv::Mat classes_scores = output_buffer.row(i).colRange(5, class_names.size() + 5);
        cv::Point class_id;
        double score;
        cv::minMaxLoc(classes_scores, NULL, &score, NULL, &class_id);
        
        
        // class score: 0~1
        if (score > thre)
        {
            float cx = output_buffer.at<float>(i, 0);
            float cy = output_buffer.at<float>(i, 1);
            float w = output_buffer.at<float>(i, 2);
            float h = output_buffer.at<float>(i, 3);
            int left = static_cast<int>((cx - 0.5 * w - paddings[2]) / paddings[0]);
            int top = static_cast<int>((cy - 0.5 * h - paddings[1]) / paddings[0]);
            int width = static_cast<int>(w / paddings[0]);
            int height = static_cast<int>(h / paddings[0]);
            cv::Rect box;
            box.x = left;
            box.y = top;
            box.width = width;
            box.height = height;

            boxes.push_back(box);
            class_ids.push_back(class_id.x);
            class_scores.push_back(score);
            confidences.push_back(confidence);
        }
    }

    // NMS
    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, confidences, conf_threshold, nms_threshold, indices);
    // cv::dnn::NMSBoxesBatched(boxes, class_scores, class_ids, 0.8, 0.8, indices);//!!!!


    // -------- Step 9. Visualize the detection results -----------
    for (size_t i = 0; i < indices.size(); i++) {
        int index = indices[i];
        int class_id = class_ids[index];

        detect_result obj;
        obj.classId = class_id;
        obj.confidence = class_scores[index];
        obj.box = boxes[index];
        detected_objects.push_back(obj);

        cv::rectangle(org_image, boxes[index], colors[class_id % 6], 2, 8);
        std::string label = class_names[class_id] + ":" + std::to_string(class_scores[index]);
        cv::putText(org_image, label, cv::Point(boxes[index].tl().x, boxes[index].tl().y - 10), cv::FONT_HERSHEY_SIMPLEX, .5, colors[class_id % 6]);
    }

    // cv::imshow("yolov5", org_image);
    // cv::waitKey(1);
    std::cout<<"检测到的物体数量："<<detected_objects.size()<<std::endl;
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> diff = end-start;
    return detected_objects;
    // std::cout << "All Time taken: " << diff.count() << " s\n";
}

