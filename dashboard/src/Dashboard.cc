#include "Dashboard.hh"

#include <QDateTime>
#include <QClipboard>
#include <QCoreApplication>
#include <QFile>
#include <QGuiApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QMetaObject>
#include <QQmlContext>
#include <QQmlError>
#include <QQuickView>
#include <QSettings>
#include <QSize>
#include <QThread>
#include <QTimer>
#include <QUrl>
#include <QDebug>

#include <cstring>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

DashboardModel::DashboardModel(QObject* parent) : QAbstractListModel(parent) {
  QFile readmeFile(":/docs/README.md");
  if (!readmeFile.open(QIODevice::ReadOnly | QIODevice::Text)) {
    qCritical() << "Could not load the embedded README:" << readmeFile.errorString();
  } else {
    readmeText_ = QString::fromUtf8(readmeFile.readAll());
  }

  QSettings settings;
  const auto savedTheme = settings.value("theme", "light").toString();
  const auto savedLanguage = settings.value("language", "en").toString();
  if (savedTheme == "light" || savedTheme == "dark") {
    theme_ = savedTheme;
  }
  if (savedLanguage == "en" || savedLanguage == "de" ||
      savedLanguage == "ar" || savedLanguage == "fa") {
    language_ = savedLanguage;
  }
}

int DashboardModel::rowCount(const QModelIndex& parent) const {
  return parent.isValid() ? 0 : visibleRows_.size();
}

QVariant DashboardModel::data(const QModelIndex& index, int role) const {
  if (!index.isValid() || index.row() < 0 || index.row() >= visibleRows_.size()) {
    return {};
  }

  const auto& event = events_.at(visibleRows_.at(index.row()));
  switch (role) {
    case TimeRole:
      return event.time;
    case SkillRole:
      return event.skill;
    case ParamsRole:
      return event.params;
    case SuccessRole:
      return event.success;
    case MessageRole:
      return event.message;
    case SampleRole:
      return false;
    case EventKindRole:
      return event.kind;
    case TaxonomyRole:
      return event.taxonomyLeaf;
    case HasOutcomeRole:
      return event.hasOutcome;
    case EventIdRole:
      return event.eventId;
    case SimulationTimeRole:
      return event.simulationTime;
    default:
      return {};
  }
}

QHash<int, QByteArray> DashboardModel::roleNames() const {
  return {{TimeRole, "eventTime"},
          {SkillRole, "skill"},
          {ParamsRole, "params"},
          {SuccessRole, "success"},
          {MessageRole, "message"},
          {SampleRole, "sample"},
          {EventKindRole, "eventKind"},
          {TaxonomyRole, "taxonomyLeaf"},
          {HasOutcomeRole, "hasOutcome"},
          {EventIdRole, "eventId"},
          {SimulationTimeRole, "simulationTime"}};
}

bool DashboardModel::connected() const {
  return connected_;
}

bool DashboardModel::readmeAvailable() const {
  return !readmeText_.isEmpty();
}

bool DashboardModel::copyReadmeToClipboard() {
  if (readmeText_.isEmpty()) {
    qWarning() << "Cannot copy README because the embedded document is empty";
    return false;
  }
  auto* clipboard = QGuiApplication::clipboard();
  if (!clipboard) {
    qWarning() << "Cannot copy README because the system clipboard is unavailable";
    return false;
  }
  clipboard->setText(readmeText_);
  return true;
}

int DashboardModel::eventCount() const {
  return events_.size();
}

int DashboardModel::successCount() const {
  return successCount_;
}

int DashboardModel::failureCount() const {
  return failureCount_;
}

bool DashboardModel::hasEvents() const {
  return !events_.isEmpty();
}

bool DashboardModel::latestIsExplanation() const {
  return !events_.isEmpty() && events_.first().kind == "explanation";
}

bool DashboardModel::latestHasOutcome() const {
  return !events_.isEmpty() && events_.first().hasOutcome;
}

QString DashboardModel::latestSkill() const {
  return events_.isEmpty() ? QString() : events_.first().skill;
}

QString DashboardModel::latestTime() const {
  return events_.isEmpty() ? QString() : events_.first().time;
}

QString DashboardModel::latestMessage() const {
  return events_.isEmpty() ? QString() : events_.first().message;
}

QString DashboardModel::latestTaxonomyLeaf() const {
  return events_.isEmpty() ? QString() : events_.first().taxonomyLeaf;
}

QString DashboardModel::latestEventId() const {
  return events_.isEmpty() ? QString() : events_.first().eventId;
}

bool DashboardModel::latestSimulationTime() const {
  return !events_.isEmpty() && events_.first().simulationTime;
}

bool DashboardModel::latestSuccess() const {
  return !events_.isEmpty() && events_.first().success;
}

QString DashboardModel::theme() const {
  return theme_;
}

QString DashboardModel::language() const {
  return language_;
}

QString DashboardModel::filter() const {
  return filter_;
}

QString DashboardModel::searchQuery() const {
  return searchQuery_;
}

bool DashboardModel::previewSamples() const {
  return previewSamples_;
}

void DashboardModel::appendEventJson(const QString& json) {
  const auto invalidEvent = [this, &json](const QString& reason) {
    qWarning().noquote() << "Invalid kitchen skill event:" << reason;
    appendEvent({QDateTime::currentDateTime().toString("HH:mm:ss"),
                 "Invalid event",
                 {},
                 false,
                 reason + ": " + json.left(300)});
  };

  QJsonParseError parseError;
  const auto document = QJsonDocument::fromJson(json.toUtf8(), &parseError);
  if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
    invalidEvent(parseError.error == QJsonParseError::NoError
                     ? "event is not a JSON object"
                     : parseError.errorString());
    return;
  }

  const auto object = document.object();
  if (object.contains("rule") || object.contains("taxonomy_leaf") ||
      object.contains("facts")) {
    const auto eventIdValue = object.value("event_id");
    const auto timeValue = object.value("time");
    const auto ruleValue = object.value("rule");
    const auto taxonomyValue = object.value("taxonomy_leaf");
    const auto factsValue = object.value("facts");
    if (!eventIdValue.isString() || !timeValue.isDouble() || !ruleValue.isString() ||
        !taxonomyValue.isString() || !factsValue.isObject()) {
      invalidEvent("explanation event is missing a valid event_id, time, rule, taxonomy_leaf, or facts field");
      return;
    }

    const auto factsDocument = QJsonDocument(factsValue.toObject());
    Event event;
    event.time = QString::number(timeValue.toDouble(), 'f', 1);
    event.skill = ruleValue.toString();
    event.params = QString::fromUtf8(factsDocument.toJson(QJsonDocument::Compact));
    event.success = false;
    event.message = QString::fromUtf8(factsDocument.toJson(QJsonDocument::Indented));
    event.hasOutcome = false;
    event.simulationTime = true;
    event.kind = "explanation";
    event.taxonomyLeaf = taxonomyValue.toString();
    event.eventId = eventIdValue.toString();
    appendEvent(std::move(event));
    return;
  }

  const auto skillValue = object.value("skill");
  const auto successValue = object.value("success");
  const auto messageValue = object.value("message");
  const auto timeValue = object.value("time");
  if (!skillValue.isString() || !successValue.isBool() || !messageValue.isString() ||
      !timeValue.isDouble()) {
    invalidEvent("event is missing a valid skill, success, message, or time field");
    return;
  }

  QString params;
  const auto paramsValue = object.value("params");
  if (paramsValue.isString()) {
    const auto rawParams = paramsValue.toString();
    QJsonParseError paramsError;
    const auto paramsDocument = QJsonDocument::fromJson(rawParams.toUtf8(), &paramsError);
    params = paramsError.error == QJsonParseError::NoError && !paramsDocument.isNull()
                 ? QString::fromUtf8(paramsDocument.toJson(QJsonDocument::Compact))
                 : rawParams;
  } else if (paramsValue.isObject()) {
    params = QString::fromUtf8(QJsonDocument(paramsValue.toObject()).toJson(QJsonDocument::Compact));
  } else if (paramsValue.isArray()) {
    params = QString::fromUtf8(QJsonDocument(paramsValue.toArray()).toJson(QJsonDocument::Compact));
  }

  const auto eventTime = QDateTime::fromMSecsSinceEpoch(
                             static_cast<qint64>(timeValue.toDouble() * 1000.0))
                             .toLocalTime()
                             .toString("HH:mm:ss");
  appendEvent({eventTime, skillValue.toString(), params, successValue.toBool(),
               messageValue.toString()});
}

void DashboardModel::setConnected(bool connected) {
  if (connected_ == connected) {
    return;
  }
  connected_ = connected;
  emit connectedChanged();
}

void DashboardModel::clearEvents() {
  if (events_.isEmpty()) {
    return;
  }
  beginResetModel();
  events_.clear();
  visibleRows_.clear();
  successCount_ = 0;
  failureCount_ = 0;
  endResetModel();
  emit eventCountChanged();
  emit eventSummaryChanged();
}

void DashboardModel::appendEvent(Event event) {
  beginResetModel();
  if (event.hasOutcome) {
    if (event.success) {
      ++successCount_;
    } else {
      ++failureCount_;
    }
  }
  events_.prepend(std::move(event));

  if (events_.size() > kMaxEvents) {
    const auto removed = events_.takeLast();
    if (removed.hasOutcome) {
      if (removed.success) {
        --successCount_;
      } else {
        --failureCount_;
      }
    }
  }
  rebuildVisibleRows();
  endResetModel();
  emit eventCountChanged();
  emit eventSummaryChanged();
}

void DashboardModel::setTheme(const QString& theme) {
  if (theme != "light" && theme != "dark") {
    qWarning() << "Ignoring unsupported dashboard theme:" << theme;
    return;
  }
  if (theme_ == theme) {
    return;
  }
  theme_ = theme;
  QSettings settings;
  settings.setValue("theme", theme_);
  settings.sync();
  if (settings.status() != QSettings::NoError) {
    qWarning() << "Could not persist dashboard theme preference";
  }
  emit themeChanged();
}

void DashboardModel::setLanguage(const QString& language) {
  if (language != "en" && language != "de" &&
      language != "ar" && language != "fa") {
    qWarning() << "Ignoring unsupported dashboard language:" << language;
    return;
  }
  if (language_ == language) {
    return;
  }
  language_ = language;
  QSettings settings;
  settings.setValue("language", language_);
  settings.sync();
  if (settings.status() != QSettings::NoError) {
    qWarning() << "Could not persist dashboard language preference";
  }
  emit languageChanged();
}

void DashboardModel::setFilter(const QString& filter) {
  if (filter != "all" && filter != "success" && filter != "failure" &&
      filter != "explanation") {
    qWarning() << "Ignoring unsupported dashboard event filter:" << filter;
    return;
  }
  if (filter_ == filter) {
    return;
  }
  beginResetModel();
  filter_ = filter;
  rebuildVisibleRows();
  endResetModel();
  emit filterChanged();
}

void DashboardModel::setSearchQuery(const QString& searchQuery) {
  if (searchQuery_ == searchQuery) {
    return;
  }
  beginResetModel();
  searchQuery_ = searchQuery;
  rebuildVisibleRows();
  endResetModel();
  emit searchQueryChanged();
}

void DashboardModel::setPreviewSamples(bool previewSamples) {
  if (previewSamples_ == previewSamples) {
    return;
  }
  previewSamples_ = previewSamples;
  emit previewSamplesChanged();
}

void DashboardModel::rebuildVisibleRows() {
  visibleRows_.clear();
  const auto query = searchQuery_.trimmed();
  for (int i = 0; i < events_.size(); ++i) {
    const auto& event = events_.at(i);
    if (filter_ == "success" && (!event.hasOutcome || !event.success)) {
      continue;
    }
    if (filter_ == "failure" && (!event.hasOutcome || event.success)) {
      continue;
    }
    if (filter_ == "explanation" && event.kind != "explanation") {
      continue;
    }
    if (!query.isEmpty() &&
        !event.skill.contains(query, Qt::CaseInsensitive) &&
        !event.params.contains(query, Qt::CaseInsensitive) &&
        !event.message.contains(query, Qt::CaseInsensitive) &&
        !event.taxonomyLeaf.contains(query, Qt::CaseInsensitive) &&
        !event.eventId.contains(query, Qt::CaseInsensitive)) {
      continue;
    }
    visibleRows_.append(i);
  }
}

int main(int argc, char** argv) {
  bool previewSamples = false;
  int outputArgc = 1;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--preview-sample") == 0) {
      previewSamples = true;
    } else {
      argv[outputArgc++] = argv[i];
    }
  }
  argc = outputArgc;
  argv[argc] = nullptr;

  rclcpp::init(argc, argv);
  QGuiApplication app(argc, argv);
  QCoreApplication::setOrganizationName("XCPS");
  QCoreApplication::setApplicationName(
      previewSamples ? "Explainable Robot Control Center Preview"
                     : "Explainable Robot Control Center");

  DashboardModel model;
  model.setPreviewSamples(previewSamples);
  auto node = std::make_shared<rclcpp::Node>(
      previewSamples ? "kitchen_dashboard_preview" : "kitchen_dashboard");
  const auto onEvent = [&model](const std_msgs::msg::String::SharedPtr message) {
    const auto payload = QString::fromStdString(message->data);
    QMetaObject::invokeMethod(
        &model, [&model, payload]() { model.appendEventJson(payload); },
        Qt::QueuedConnection);
  };
  auto skillSubscription = node->create_subscription<std_msgs::msg::String>(
      "/kitchen_skills/events", rclcpp::QoS(rclcpp::KeepLast(100)).reliable(), onEvent);
  auto explanationSubscription = node->create_subscription<std_msgs::msg::String>(
      "/kitchen/events", rclcpp::QoS(rclcpp::KeepLast(100)).reliable(), onEvent);

  QQuickView view;
  view.setTitle(previewSamples ? "XCPS - Dashboard Preview"
                               : "XCPS - Explainable Robot Control Center");
  view.setMinimumSize(QSize(320, 520));
  view.rootContext()->setContextProperty("dashboardModel", &model);
  view.setResizeMode(QQuickView::SizeRootObjectToView);
  view.setSource(QUrl("qrc:/qml/Dashboard.qml"));
  if (view.status() == QQuickView::Error) {
    for (const auto& error : view.errors()) {
      qCritical().noquote() << error.toString();
    }
    rclcpp::shutdown();
    return 1;
  }

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node);
  auto* rosThread = QThread::create([executor]() { executor->spin(); });
  rosThread->start();

  QTimer connectionTimer;
  QObject::connect(&connectionTimer, &QTimer::timeout, &model,
                   [&model, node, &connectionTimer, &app]() {
    if (!rclcpp::ok()) {
      connectionTimer.stop();
      app.quit();
      return;
    }
    model.setConnected(node->count_publishers("/kitchen_skills/events") > 0 ||
                       node->count_publishers("/kitchen/events") > 0);
  });
  connectionTimer.start(1000);

  view.show();
  const int result = app.exec();
  connectionTimer.stop();
  if (rclcpp::ok()) {
    executor->cancel();
  }
  rosThread->wait();
  delete rosThread;
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}