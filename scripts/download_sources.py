import os
import re
import json
import urllib.request
import urllib.error
from bs4 import BeautifulSoup

HEADERS = {
    'User-Agent': 'Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/120.0.0.0 Safari/537.36',
    'Accept': 'text/html,application/xhtml+xml,application/xml;q=0.9,*/*;q=0.8',
    'Accept-Language': 'en-US,en;q=0.9,vi;q=0.8',
}

SOURCES = [
    {
        "id": "01",
        "title": "aerial_autonomy_stack_ros2_arxiv",
        "url": "https://arxiv.org/html/2602.07264v1",
        "desc": "aerial-autonomy-stack—a Faster-than-real-time, Autopilot-agnostic, ROS2 Framework to Simulate and Deploy Perception-based Drones (arXiv:2602.07264v1)"
    },
    {
        "id": "02",
        "title": "ardupilot_vs_px4_drone_dojo",
        "url": "https://dojofordrones.com/ardupilot-vs-px4/",
        "desc": "ArduPilot VS PX4 | Which Is Better? - Drone Dojo"
    },
    {
        "id": "03",
        "title": "ardupilot_vs_px4_wezom",
        "url": "https://wezom.com/blog/ardupilot-vs-px4-choosing-the-best-autopilot-and-flight-controller-for-commercial-drones",
        "desc": "ArduPilot vs PX4: Choosing the Best Autopilot and Flight Controller for Commercial Drones - Wezom"
    },
    {
        "id": "04",
        "title": "ardupilot_vs_px4_dronetrader",
        "url": "https://blog.dronetrader.com/ardupilot-vs-px4/",
        "desc": "ArduPilot vs PX4: Open-Source Autopilots, Mission Planner and QGroundControl Explained - DroneTrader"
    },
    {
        "id": "06",
        "title": "dji_pilot_industry_app_developer",
        "url": "https://developer.dji.com/mobile-sdk-v5",
        "desc": "Build Your Industry Application in DJI Pilot - DJI Developer (Mobile SDK v5)"
    },
    {
        "id": "07",
        "title": "choosing_right_uav_architecture",
        "url": "https://www.unmannedsystemstechnology.com/feature/choosing-the-right-uav-architecture-px4-ardupilot-dronecan-mavlink/",
        "desc": "Choosing the Right UAV Architecture: PX4, ArduPilot, DroneCAN & MAVLink - Unmanned Systems Technology"
    },
    {
        "id": "08",
        "title": "dji_payload_sdk_api_docs",
        "url": "https://developer.dji.com/api-reference/android-api/Components/Payload/DJIPayload.html",
        "desc": "class Payload - DJI Mobile SDK Documentation"
    },
    {
        "id": "09",
        "title": "dji_api_docs_endpoints",
        "url": "https://apis.io/providers/dji/",
        "desc": "DJI API - Docs, Endpoints & OpenAPI | APIs.io"
    },
    {
        "id": "10",
        "title": "dji_msdk_v5_3_overview_youtube",
        "url": "https://www.youtube.com/watch?v=D75KEvEhGec",
        "desc": "DJI Mobile SDK V5.3 overview (Video reference)"
    },
    {
        "id": "11",
        "title": "dji_payload_sdk_github",
        "url": "https://raw.githubusercontent.com/dji-sdk/Payload-SDK/master/README.md",
        "desc": "DJI Payload SDK Official Repository - GitHub README"
    },
    {
        "id": "12",
        "title": "dji_vs_pixhawk_marvelmind",
        "url": "https://marvelmind.com/dji_vs_pixhawk/",
        "desc": "DJI vs. PixHawk/ArduPilot/PX4 - Marvelmind Robotics"
    },
    {
        "id": "13",
        "title": "aerial_robotic_landscape_education",
        "url": "https://ros-aerial.github.io/aerial_robotic_landscape/education_and_tutorial/",
        "desc": "Education and tutorials - Aerial Robotics Landscape - GitHub Pages"
    },
    {
        "id": "14",
        "title": "ros2_gazebo_px4_uxrce_dds_medium",
        "url": "https://medium.com/@erdem.ku.3.14/ros2-humble-gazebo-harmonic-px4-ve-micro-xrce-dds-agent-client-installation-aad32d8f5669",
        "desc": "ROS2 Humble, Gazebo Harmonic, PX4, uXRCE-DDS Agent & Client Installation - Medium (Erdem)"
    },
    {
        "id": "15",
        "title": "ros2_gazebo_learning_roadmap_scribd",
        "url": "https://www.scribd.com/document/883842340/ROS-2-Gazebo-Learning-Roadmap",
        "desc": "ROS 2 & Gazebo Learning Roadmap - Scribd"
    },
    {
        "id": "16",
        "title": "master_ros_drone_programming_book",
        "url": "https://www.abebooks.com/9798268998030/Master-ROS-Drone-Programming-Step-by-Step/plp",
        "desc": "Master ROS Drone Programming: Step-by-Step Guide - RANYUE, KAELORN (AbeBooks)"
    },
    {
        "id": "17",
        "title": "dji_mobile_sdk_portal",
        "url": "https://developer.dji.com/mobile-sdk",
        "desc": "Mobile SDK V5 - DJI Developer Portal"
    },
    {
        "id": "18",
        "title": "programming_drones_ros2_construct",
        "url": "https://www.theconstruct.ai/ros-courses-programming-drones-ros-2/",
        "desc": "Programming Drones with ROS (Python) - The Construct"
    },
    {
        "id": "19",
        "title": "px4_vs_ardupilot_abots",
        "url": "https://a-bots.com/blog/PX4-vs-ArduPilot",
        "desc": "PX4 vs ArduPilot: Build Powerful Drone Control Apps - A-bots"
    },
    {
        "id": "20",
        "title": "px4_vs_ardupilot_think_robotics",
        "url": "https://thinkrobotics.com/blogs/learn/px4-vs-ardupilot-complete-comparison-guide-for-drone-developers",
        "desc": "PX4 vs ArduPilot: Complete Comparison Guide for Drone Developers - Think Robotics"
    },
    {
        "id": "21",
        "title": "ros2_for_drones_google_books",
        "url": "https://books.google.com/books/about/ROS_2_for_Drones.html?id=Qwcj0gEACAAJ",
        "desc": "ROS 2 for Drones: Designing Navigation Stacks for Autonomous Aerial Vehicle - Rion Frost"
    },
    {
        "id": "22",
        "title": "ros_drone_programming_101_google_books",
        "url": "https://books.google.com/books/about/ROS_Drone_Programming_101.html?id=Jsua0QEACAAJ",
        "desc": "ROS Drone Programming 101: Build Autonomous UAVs with Python and ROS - Kalen Virell"
    }
]

def clean_html_to_markdown(html_content, title, url):
    soup = BeautifulSoup(html_content, 'html.parser')
    
    # Remove script, style, nav, footer, header tags
    for tag in soup(['script', 'style', 'nav', 'footer', 'header', 'noscript', 'aside', 'svg']):
        tag.decompose()
        
    # Find main article or body
    main = soup.find('main') or soup.find('article') or soup.find('div', {'id': re.compile(r'content|main|article', re.I)}) or soup.body
    
    if not main:
        return f"# {title}\n\nURL: {url}\n\n*Không thể trích xuất nội dung.*\n"
        
    lines = []
    lines.append(f"# {title}\n")
    lines.append(f"> **Nguồn gốc / URL:** {url}\n\n---\n")
    
    for element in main.find_all(['h1', 'h2', 'h3', 'h4', 'p', 'ul', 'ol', 'pre', 'code', 'blockquote', 'table']):
        if element.name in ['h1', 'h2', 'h3', 'h4']:
            level = int(element.name[1])
            text = element.get_text(strip=True)
            if text:
                lines.append(f"\n{'#' * (level + 1)} {text}\n")
        elif element.name == 'p':
            text = element.get_text(strip=True)
            if text and len(text) > 10:
                lines.append(f"{text}\n")
        elif element.name in ['ul', 'ol']:
            for li in element.find_all('li', recursive=False):
                li_text = li.get_text(strip=True)
                if li_text:
                    lines.append(f"- {li_text}")
            lines.append("")
        elif element.name == 'pre':
            code_text = element.get_text()
            if code_text.strip():
                lines.append(f"```text\n{code_text.strip()}\n```\n")
        elif element.name == 'blockquote':
            bq_text = element.get_text(strip=True)
            if bq_text:
                lines.append(f"> {bq_text}\n")
                
    content = "\n".join(lines)
    # clean extra empty lines
    content = re.sub(r'\n{3,}', '\n\n', content)
    return content

def fetch_source(src, output_dir):
    filename = f"{src['id']}_{src['title']}.md"
    filepath = os.path.join(output_dir, filename)
    print(f"[*] Đang tải [{src['id']}] {src['title']}...")
    
    req = urllib.request.Request(src['url'], headers=HEADERS)
    try:
        with urllib.request.urlopen(req, timeout=15) as resp:
            content_type = resp.headers.get('Content-Type', '')
            raw_data = resp.read()
            
            # If plain text/markdown (e.g. GitHub raw README)
            if 'text/plain' in content_type or src['url'].endswith('.md'):
                text = raw_data.decode('utf-8', errors='replace')
                md_content = f"# {src['desc']}\n> **URL:** {src['url']}\n\n---\n\n{text}"
            else:
                html = raw_data.decode('utf-8', errors='replace')
                md_content = clean_html_to_markdown(html, src['desc'], src['url'])
                
            with open(filepath, 'w', encoding='utf-8') as f:
                f.write(md_content)
            print(f"[+] Thành công: {filename} ({len(md_content)} ký tự)")
            return True, filename, len(md_content)
    except Exception as e:
        print(f"[-] Lỗi khi tải {src['url']}: {e}")
        # Ghi nhận file tóm tắt dự phòng
        fallback_content = f"# {src['desc']}\n\n> **URL:** {src['url']}\n> **Trạng thái:** Tải tự động thất bại ({str(e)}). Dưới đây là thông tin nhận diện tài liệu.\n\n---\n\n## Giới Thiệu Tài Liệu\n- **Tên:** {src['desc']}\n- **Đường dẫn:** {src['url']}\n- **Nhiệm vụ trong hệ thống UAV:** Nguồn tham khảo đối sánh trong cuốn sổ tay *Kiến Trúc và Lập Trình Drone Tự Hành*.\n"
        with open(filepath, 'w', encoding='utf-8') as f:
            f.write(fallback_content)
        return False, filename, str(e)

if __name__ == '__main__':
    out_dir = r"d:\Project\UAV\Flight-Controller\docs\sources"
    os.makedirs(out_dir, exist_ok=True)
    results = []
    for s in SOURCES:
        success, fn, info = fetch_source(s, out_dir)
        results.append({"id": s['id'], "file": fn, "success": success, "info": info})
        
    summary_path = os.path.join(out_dir, "sources_manifest.json")
    with open(summary_path, 'w', encoding='utf-8') as f:
        json.dump(results, f, indent=2, ensure_ascii=False)
    print("\n[V] Đã hoàn tất tải toàn bộ tài liệu nguồn.")
