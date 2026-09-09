cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base_constraints
./scripts/start_isaac_mobile_base.sh


cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base_constraints
./scripts/start_ocs2_mobile.sh


cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base_constraints
./scripts/monitor_21d_sphere_test.sh


查询残留pid：
cd /home/lixiang/PROJECT/R1PROVRTeleop/fiveages_r1pro_legubiao_humble_mobile_base_constraints
fuser -v cache/locks/ocs2_mobile.lock

例如pid为2234822 和 2234848：
kill -INT 2234822 2234848
sleep 5
fuser -v cache/locks/ocs2_mobile.lock
若扔残留，则：
kill -TERM 2234822 2234848
sleep 3
fuser -v cache/locks/ocs2_mobile.lock