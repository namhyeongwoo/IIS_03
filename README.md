# Dual-Arm Mobile Robot — A* Search Visualization

A* 탐색 알고리즘을 4가지 휴리스틱으로 비교하는 시각화 프로젝트입니다.  
외부 패키지 없이 Python 표준 라이브러리만 사용합니다.

## 요구사항

- Python 3.8 이상

## 실행

```bash
python main.py
```

실행하면 콘솔에 각 휴리스틱의 탐색 결과를 출력하고, `visualization.html`을 생성합니다.  
생성된 HTML 파일을 브라우저에서 열면 탐색 과정과 최적 경로를 시각화해서 볼 수 있습니다.

H0(UCS)는 탐색 노드가 많아 느리므로 기본적으로 제외됩니다. 포함하려면:

```bash
python main.py --with-h0
```

## 구조

```
main.py                          # 실행 진입점
search.py                        # AIMA Problem / Node / 그래프 구현
algorithms.py                    # A*, UCS, Greedy 알고리즘
runner.py                        # 실행 및 벤치마크 유틸리티
tracer.py                        # 탐색 과정 추적 (시각화용)
export.py                        # visualization.html 생성
visualization_template.html      # 시각화 HTML 템플릿
problems/
  dual_arm_robot/
    env.py                       # 환경 정의 (맵, 객체, 문)
    problem.py                   # AIMA Problem 서브클래스
    heuristics.py                # H0 ~ H3 휴리스틱 정의
```

## 휴리스틱

| 이름 | 설명 | 허용적(Admissible) |
|------|------|:-----------------:|
| H0   | 제로 휴리스틱 (= UCS) | ✓ |
| H1   | 미배달 객체 거리 합 | ✓ |
| H2   | H1 + 가장 가까운 미수거 객체까지의 거리 | ✗ |
| H3   | H1 + 필요한 문 개방 비용 | ✓ |
