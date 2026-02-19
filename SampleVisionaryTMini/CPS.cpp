/*==============================================================================
기존 원본 코드의 아래 부분 (원본 코드의 442번째 줄)
// Find the closest valid bucket
for (int i = 0; i < NUM_BUCKETS; i++) {
if (is_valid_bucket[i]) {
    // Found the closest valid bucket
    float avgZ = buckets[i].sum_z / buckets[i].count;
    return static_cast<int>(avgZ);
삭제 후 로직 추가하면 됩니다.
위에는 원문 그대로입니다.
============================================================================*/

// Find the closest valid bucket
int selected_index = -1;
int final_result_z = minZ;

for (int i = 0; i < NUM_BUCKETS; i++) {
    if (is_valid_bucket[i]) {
        selected_index = i;
        float avgZ = buckets[i].sum_z / buckets[i].count;
        final_result_z = static_cast<int>(avgZ);
        break;
    }
}
// -------------------------------------------------------------
    // [보정 로직] 
    // + 컨테이너 유무 판단 로직(Y좌표(-750) 기준 위에 물체가 있는지 없는지 판단 -> 샤시 포지션 기준으로 실제 샤시가 위인지 아래인지, 컨테이너가 있는지 없는지 등을 판단)
    // -------------------------------------------------------------
bool is_corrected = false;          // 보정이 수행되었는지 여부
int original_result_z = final_result_z; // 보정 전 원래 계산된 Z(거리) 값
float z_diff_val = 0.0f;            // 기존 결과값과 레이저로 찾은 실제 면과의 거리 차이
size_t beam_point_count = 0;        // 레이저 범위 안에 들어온 점의 개수
bool check_performed = false;       // 레이저 검사가 유효하게 수행되었는지 여부
int correction_amount = 0;          // 최종적으로 보정할 수치 (10mm 단위)

float center_x = 0.0f;
float center_y = 0.0f;

// 최적화 적용으로 인한 변경부분

if (selected_index != -1) {
    center_x = m_minX + (m_maxX - m_minX) / 2.0f; //+-1350
    center_y = -750.0f;

    // -------------------------------------------------------
    // 1. [영역 범위 미리 계산]
    // 설명: 반복문(Loop) 안에서 매번 좌표를 계산하면 성능이 저하되므로,
    //      Loop 진입 전에 필요한 모든 검사 영역(Box)을 미리 계산하여 상수로 만듭니다.
    // -------------------------------------------------------

    // (A) 밀도 체크용 범위
    // 설명: 컨테이너 유무를 판단하기 위해 물체 위쪽 허공(Y: +50 ~ +300)을 검사합니다.
    const float den_min_x = center_x - 20.0f;
    const float den_max_x = center_x + 20.0f;
    const float den_min_y = center_y + 50.0f;
    const float den_max_y = center_y + 300.0f;
    const float den_min_z = final_result_z - 0.0f;
    const float den_max_z = final_result_z + 400.0f;

    // (B) 컨테이너 모드 범위
    // 설명: Y좌표 기준 위에 물체가 있는 경우 탐색 위치입니다.
    const float con_min_x = center_x - 20.0f;
    const float con_max_x = center_x + 20.0f;
    const float con_min_y = center_y - 1.0f;
    const float con_max_y = center_y + 150.0f;

    // (C) 빈 샤시 모드 범위
    // 설명: Y좌표 기준 위에 물체가 없는 경우 탐색 위치입니다.
    const float cha_min_x = center_x - 20.0f;
    const float cha_max_x = center_x + 20.0f;
    const float cha_min_y = center_y - 120.0f;
    const float cha_max_y = center_y + 10.0f;

    // 빔 공통 Z 범위 (Beam Z Range)
    // 설명: 거리 측정에 사용할 유효 Z값 범위입니다.
    const float beam_min_z = final_result_z - 0.0f;
    const float beam_max_z = final_result_z + 400.0f;

    // -------------------------------------------------------
    // 2. [데이터 통합 수집]
    // 설명: 최적화를 위해 [밀도확인 + 컨테이너 데이터 수집 + 샤시 데이터 수집]을 한번에 처리 합니다.
    // -------------------------------------------------------
    int density_count = 0;
    std::vector<float> points_for_container;
    std::vector<float> points_for_chassis;

    // 벡터 메모리 예약
    points_for_container.reserve(200);
    points_for_chassis.reserve(200);

    // 클라우드 하나를 받아서 3가지 조건(밀도, 컨테이너빔, 샤시빔)을 동시에 체크
    auto process_cloud_optimized = [&](const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
        if (!cloud) return;

        for (const auto& pt : cloud->points) {
            // Z축이 설정 영역(MinZ ~ MaxZ) 밖이면, XY 좌표는 건너뜁니다.
            if (pt.z < den_min_z || pt.z > den_max_z) continue;

            // 1) 밀도 체크
            // 위쪽 허공에 점이 있는지 확인하여 density_count를 증가시킵니다.
            if (pt.z >= den_min_z && pt.z <= den_max_z) {
                if (pt.x >= den_min_x && pt.x <= den_max_x &&
                    pt.y >= den_min_y && pt.y <= den_max_y) {
                    density_count++;
                }
            }

            // 2) 영역 데이터 수집
            // 컨테이너/샤시 둘 다 유효한 Z 범위 내에 있다면 데이터를 미리 수집해둡니다.
            if (pt.z >= beam_min_z && pt.z <= beam_max_z) {

                // X축 범위 체크
                if (pt.x >= con_min_x && pt.x <= con_max_x) {

                    // [컨테이너 후보군 저장] -> 컨테이너일 경우 사용할 데이터 미리 확보
                    if (pt.y >= con_min_y && pt.y <= con_max_y) {
                        points_for_container.push_back(pt.z);
                    }

                    // [빈 샤시 후보군 저장] -> 빈 샤시일 경우 사용할 데이터 미리 확보
                    if (pt.y >= cha_min_y && pt.y <= cha_max_y) {
                        points_for_chassis.push_back(pt.z);
                    }
                }
            }
        }
        };

    // 3개의 클라우드에 대해 각각 한 번씩만 수행 (기존 총 6회 순회 -> 3회 순회로 단축)
    process_cloud_optimized(m_filteredCloud);
    process_cloud_optimized(m_voxelizedCloud);
    process_cloud_optimized(m_filteredCloud2);


    // -------------------------------------------------------
    // 3. [모드 결정 및 데이터 선택]
    // 설명: 수집된 density_count를 바탕으로 모드를 결정하고,
    //      미리 모아둔 두 벡터 중 하나를 선택합니다.
    // -------------------------------------------------------
    bool is_container = (density_count >= 30); // 점이 30개 이상이면 물체(컨테이너)가 있다고 판단

    // 결정된 모드에 따라 사용할 벡터를 포인터로 가리킴 
    std::vector<float>* selected_points = is_container ? &points_for_container : &points_for_chassis;

    beam_point_count = selected_points->size(); // 최종 수집된 점 개수

    // -------------------------------------------------------
    // 4. [기존 계산 로직 수행] 
    // 설명: 선택된 점들의 평균을 구하고, 기존 값과 비교하여 보정합니다.
    // -------------------------------------------------------
    if (beam_point_count >= 5) {
        check_performed = true;

        // 오름차순 정렬 (가장 가까운 점부터 사용하기 위함)
        std::sort(selected_points->begin(), selected_points->end());

        int start_idx = 0;
        int end_idx = 0;

        if (is_container) {
            // [컨테이너] 상위 10개 점 사용
            start_idx = 0;
            end_idx = std::min((int)beam_point_count, 10);
        }
        else {
            // [빈 샤시] 상위 5개 점 사용
            if (beam_point_count >= 5) {
                start_idx = 0;
                end_idx = 5;
            }
            else {
                start_idx = 0;
                end_idx = (int)beam_point_count;
            }
        }

        // 선택된 점들의 Z값 합계 계산
        float sum_val = 0.0f;
        int count_val = 0;

        for (int i = start_idx; i < end_idx; ++i) {
            sum_val += (*selected_points)[i];
            count_val++;
        }

        // 평균 거리 계산 및 최종 보정 수행
        if (count_val > 0) {
            float avg_dist = sum_val / static_cast<float>(count_val); // 레이저로 측정한 실제 평균 거리
            z_diff_val = avg_dist - final_result_z;                   // 기존 결과값과의 차이

            // 컨테이너는 350mm, 빈 샤시는 300mm 이내의 차이만 정상으로 간주(임시)
            float threshold_max = is_container ? 400.0f : 400.0f;

            // 차이가 20mm 이상이고 임계값 이내일 때만 보정 수행
            if (z_diff_val >= 20.0f && z_diff_val <= threshold_max) {
                correction_amount = (static_cast<int>(z_diff_val) / 10) * 10; // 10mm 단위로 내림(단위 고정의 이유는 실제 위치보다 더 들어가는 경우의 방지를 위함)
                final_result_z += correction_amount;
                is_corrected = true;
            }
        }
    }
}
return final_result_z;
}