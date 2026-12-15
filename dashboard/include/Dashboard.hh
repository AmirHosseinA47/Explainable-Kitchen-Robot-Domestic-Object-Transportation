#pragma once

#include <QAbstractListModel>
#include <QString>
#include <QVector>

class DashboardModel final : public QAbstractListModel {
  Q_OBJECT
  Q_PROPERTY(bool connected READ connected NOTIFY connectedChanged)
  Q_PROPERTY(bool readmeAvailable READ readmeAvailable CONSTANT)
  Q_PROPERTY(int eventCount READ eventCount NOTIFY eventCountChanged)
  Q_PROPERTY(int successCount READ successCount NOTIFY eventSummaryChanged)
  Q_PROPERTY(int failureCount READ failureCount NOTIFY eventSummaryChanged)
  Q_PROPERTY(bool hasEvents READ hasEvents NOTIFY eventSummaryChanged)
  Q_PROPERTY(bool latestIsExplanation READ latestIsExplanation NOTIFY eventSummaryChanged)
  Q_PROPERTY(bool latestHasOutcome READ latestHasOutcome NOTIFY eventSummaryChanged)
  Q_PROPERTY(QString latestSkill READ latestSkill NOTIFY eventSummaryChanged)
  Q_PROPERTY(QString latestTime READ latestTime NOTIFY eventSummaryChanged)
  Q_PROPERTY(QString latestMessage READ latestMessage NOTIFY eventSummaryChanged)
  Q_PROPERTY(QString latestTaxonomyLeaf READ latestTaxonomyLeaf NOTIFY eventSummaryChanged)
  Q_PROPERTY(QString latestEventId READ latestEventId NOTIFY eventSummaryChanged)
  Q_PROPERTY(bool latestSimulationTime READ latestSimulationTime NOTIFY eventSummaryChanged)
  Q_PROPERTY(bool latestSuccess READ latestSuccess NOTIFY eventSummaryChanged)
  Q_PROPERTY(QString theme READ theme WRITE setTheme NOTIFY themeChanged)
  Q_PROPERTY(QString language READ language WRITE setLanguage NOTIFY languageChanged)
  Q_PROPERTY(QString filter READ filter WRITE setFilter NOTIFY filterChanged)
  Q_PROPERTY(QString searchQuery READ searchQuery WRITE setSearchQuery NOTIFY searchQueryChanged)
  Q_PROPERTY(bool previewSamples READ previewSamples WRITE setPreviewSamples
                 NOTIFY previewSamplesChanged)

 public:
  enum Role {
    TimeRole = Qt::UserRole + 1,
    SkillRole,
    ParamsRole,
    SuccessRole,
    MessageRole,
    SampleRole,
    EventKindRole,
    TaxonomyRole,
    HasOutcomeRole,
    EventIdRole,
    SimulationTimeRole
  };

  explicit DashboardModel(QObject* parent = nullptr);

  int rowCount(const QModelIndex& parent = QModelIndex()) const override;
  QVariant data(const QModelIndex& index, int role = Qt::DisplayRole) const override;
  QHash<int, QByteArray> roleNames() const override;

  bool connected() const;
  bool readmeAvailable() const;
  int eventCount() const;
  int successCount() const;
  int failureCount() const;
  bool hasEvents() const;
  bool latestIsExplanation() const;
  bool latestHasOutcome() const;
  QString latestSkill() const;
  QString latestTime() const;
  QString latestMessage() const;
  QString latestTaxonomyLeaf() const;
  QString latestEventId() const;
  bool latestSimulationTime() const;
  bool latestSuccess() const;
  QString theme() const;
  QString language() const;
  QString filter() const;
  QString searchQuery() const;
  bool previewSamples() const;
  Q_INVOKABLE bool copyReadmeToClipboard();

 public slots:
  void appendEventJson(const QString& json);
  void setConnected(bool connected);
  void clearEvents();
  void setTheme(const QString& theme);
  void setLanguage(const QString& language);
  void setFilter(const QString& filter);
  void setSearchQuery(const QString& searchQuery);
  void setPreviewSamples(bool previewSamples);

 signals:
  void connectedChanged();
  void eventCountChanged();
  void eventSummaryChanged();
  void themeChanged();
  void languageChanged();
  void filterChanged();
  void searchQueryChanged();
  void previewSamplesChanged();

 private:
  struct Event {
    QString time;
    QString skill;
    QString params;
    bool success;
    QString message;
    bool hasOutcome = true;
    bool simulationTime = false;
    QString kind = "skill";
    QString taxonomyLeaf;
    QString eventId;
  };

  void appendEvent(Event event);
  void rebuildVisibleRows();

  static constexpr int kMaxEvents = 100;
  QVector<Event> events_;
  QVector<int> visibleRows_;
  int successCount_ = 0;
  int failureCount_ = 0;
  bool connected_ = false;
  bool previewSamples_ = false;
  QString theme_ = "light";
  QString language_ = "en";
  QString filter_ = "all";
  QString searchQuery_;
  QString readmeText_;
};